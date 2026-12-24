#include "stm32f10x.h"

/* Configuration and calibration */
#ifndef ENABLE_POWER_MEASUREMENT
#define ENABLE_POWER_MEASUREMENT 1
#endif
#ifndef ENABLE_LCD
#define ENABLE_LCD 1
#endif
#if ENABLE_LCD && !ENABLE_POWER_MEASUREMENT
#error The LCD target requires the power diagnostics
#endif

#define RX_SAMPLE_HZ       500000U
#define RX_BLOCK_SAMPLES   25U
#define HCLK_HZ            72000000U
#define LCD_BUS_HZ         100000U
#define LCD_I2C_ADDRESS    0x27U  /* Seven-bit address */

/* Replace nominal values with measurements from the final assembly. */
#ifndef RX_CALIBRATED
#define RX_CALIBRATED      1U    /* Set to 1 after recording all measurements. */
#endif
#ifndef TX_REF_MA
#define TX_REF_MA          62U   /* Average current in ASCII OOK mode, mA. */
#endif
#ifndef TX_REF_MV
#define TX_REF_MV          3000U /* TX supply voltage during the same run, mV. */
#endif
#define RX_LOAD_MOHM       5000U /* Actual load resistance, milliohms. */
#define ADC_REF_MV         3300U /* Measured ADC VDDA, mV. */
#define RX_INV_GAIN_MILLI  3000U /* 3.000 = 3000, V_load_AC / V_ADC_AC. */
#define POWER_INTERVAL_MS  800U  /* Ten 80-ms OOK frames by default. */

#if ENABLE_POWER_MEASUREMENT
enum { POWER_WAIT, POWER_LIVE, POWER_CLIPPED, POWER_LOST, POWER_STALE, POWER_CONFIG };

typedef struct {
    uint32_t sequence, status, valid, calibration_valid, clipping, over_100;
    uint32_t mean_adc_q8, adc_rms_mv, load_rms_mv, output_uw, input_ref_uw;
    uint32_t efficiency_permille, updates, invalid_windows, clipped_samples;
    uint32_t max_accumulate_cycles, max_scale_cycles;
} PowerDiagnostics;

extern volatile PowerDiagnostics rx_power;
void Power_Init(void);
void Power_Accumulate(const uint16_t block[RX_BLOCK_SAMPLES]);
void Power_Lost(void);
uint32_t Power_Service(uint32_t now);
static void Peak_Reset(void);
#endif

#if ENABLE_LCD
enum { LCD_INITIALIZING, LCD_READY, LCD_RETRY };
enum { LCD_I2C_IDLE, LCD_I2C_BUSY, LCD_I2C_ERROR };

typedef struct {
    uint32_t init_status, i2c_status, errors, recoveries, display_updates;
    uint32_t last_error, max_service_cycles;
} LCDDiagnostics;

extern volatile LCDDiagnostics rx_lcd;
void LCD_Init(uint32_t now);
void LCD_Service(uint32_t now, const volatile char *payload, uint32_t payload_valid,
                 uint32_t accepted_frames);
#endif

/* OOK decoder and ADC/DMA acquisition */
#define RX_DIAGNOSTIC    1
#define RX_TEST_PATTERN  2
#define RX_ASCII         3
#ifndef RX_MODE
#define RX_MODE RX_ASCII
#endif
#if RX_MODE != RX_DIAGNOSTIC && RX_MODE != RX_TEST_PATTERN && RX_MODE != RX_ASCII
#error RX_MODE must be 1, 2, or 3
#endif

#define RX_PAYLOAD_LENGTH  6U
#define FRAME_BITS         64U
#define BIT_SAMPLES        (RX_SAMPLE_HZ / 1000U)
#define Q                  32U
#define BIT_Q              (BIT_SAMPLES * Q)
#define BLOCK_Q            (RX_BLOCK_SAMPLES * Q)
#define MIN_BIT_Q          (BIT_Q * 94U / 100U)
#define MAX_BIT_Q          (BIT_Q * 106U / 100U)
#define SEARCH_MARGIN      24U
#define MIN_SEPARATION     32U
#define MAX_WINDOWS        15U
#define FLOOR_BLOCKS       (2U * BIT_SAMPLES / RX_BLOCK_SAMPLES)
#define STATS_SAMPLES      (RX_SAMPLE_HZ / 10U)
#define STALE_SAMPLES      (250U * BIT_SAMPLES)
#define DMA_SAMPLES        (2U * RX_BLOCK_SAMPLES)

typedef struct {
    uint32_t signature, mode, sample_rate_hz, acquisition_status;
    uint32_t adc_min, adc_max, adc_mean, adc_pp;
    uint32_t activity_on, activity_off, decision_threshold, search_threshold;
    uint32_t carrier_active, bit_period_q5, pattern_bits, pattern_bit_count;
    uint32_t link_valid, payload_valid, message_sequence;
    uint32_t good_patterns, failed_patterns, valid_frames, invalid_frames, timeouts;
    uint32_t dma_errors, dma_overruns, missed_samples, acquisition_restarts;
    uint32_t max_service_cycles, adc_sequence;
    char payload[8];
} RxDiagnostics;

enum {
    FRAME_OK = 0, BAD_TIMING, BAD_SEPARATION, BAD_PREAMBLE, BAD_SYNC,
    BAD_VOTE, SHORT_WINDOW, BAD_ASCII, LOST_ACQUISITION
};

typedef struct {
    uint32_t sequence, start_sample, period_q5, preamble_on, preamble_off, threshold;
    uint32_t good_count, bad_count, bits_decoded, bits_measured, reason, sync;
    uint8_t bytes[8];
    uint16_t activity[FRAME_BITS];
    uint8_t decision[FRAME_BITS], votes[FRAME_BITS];
} RxSnapshot;

typedef struct {
    uint32_t hold, accepted_slot, rejected_slot;
} RxCapture;

volatile RxDiagnostics rx_diag = { .signature = 0x52584F4BU, .mode = RX_MODE };
volatile RxCapture rx_capture = { 0U, 1U, 2U };
volatile RxSnapshot rx_snapshots[3];
volatile struct {
    uint32_t reject[LOST_ACQUISITION + 1U]; /* Index 0 reserved. */
    uint32_t recovered_votes, max_decode_cycles, max_aux_cycles;
    uint32_t service_budget_hits, min_dma_slack_samples;
    uint32_t reference_valid, reference_matches, reference_mismatches;
    char first_payload[8];
} rx_detail = { .min_dma_slack_samples = RX_BLOCK_SAMPLES };

enum { NO_BLOCK, BLOCK_READY, DMA_FAULT, OVERRUN, SAMPLE_LOSS };

static inline uint32_t Acquisition_WaitStatus(uint32_t elapsed_us)
{
    return elapsed_us > 110U ? SAMPLE_LOSS : NO_BLOCK;
}

static inline uint32_t Acquisition_Progress(uint32_t produced, uint16_t triggered, uint16_t retired)
{
    if (produced < RX_BLOCK_SAMPLES) { return OVERRUN; }
    if ((uint16_t)(triggered - retired) != produced + 1U) { return SAMPLE_LOSS; }
    return BLOCK_READY;
}

typedef struct {
    uint32_t sample, last_valid, idle_since;
    uint32_t phase_q, period_q, edges[8];
    int32_t previous_error;
    uint32_t stats_sum, stats_count;
    uint16_t stats_min, stats_max, floor, floor_min, threshold;
    uint16_t windows[MAX_WINDOWS];
    uint8_t floor_blocks, history, high_windows, active, receiving, index;
    uint8_t edge_mask, edge_bit, window_count, window_on, timed_out, seen_on, seen_off;
    uint8_t wide_count, wide_on, left_count, left_on, right_count, right_on;
    uint8_t idle_ready;
} Receiver;

static Receiver rx;
static uint8_t work_slot;
static uint32_t generation;

static void ResetVotes(void)
{
    rx.window_count = rx.window_on = 0U;
    rx.wide_count = rx.wide_on = 0U;
    rx.left_count = rx.left_on = rx.right_count = rx.right_on = 0U;
}

static void ClearMessage(void)
{
    rx_diag.link_valid = 0U;
    rx_diag.payload_valid = 0U;
    for (uint32_t i = 0U; i < sizeof(rx_diag.payload); ++i) {
        rx_diag.payload[i] = '\0';
    }
}

static void Rx_Reset(void)
{
    rx = (Receiver){0};
    rx.stats_min = 4095U;
    rx.floor_min = 4095U;
    rx_diag.carrier_active = 0U;
    rx_diag.activity_on = 0U;
    rx_diag.activity_off = 0U;
    rx_diag.decision_threshold = SEARCH_MARGIN;
    rx_diag.search_threshold = SEARCH_MARGIN;
    rx_diag.bit_period_q5 = 0U;
    ClearMessage();
}

static void BeginFrame(uint32_t edge, uint16_t threshold)
{
    volatile RxSnapshot *s = &rx_snapshots[work_slot];
    s->sequence = (++generation << 1) | 1U;
    s->start_sample = edge;
    s->period_q5 = BIT_Q;
    s->preamble_on = 0U;
    s->preamble_off = 0U;
    s->threshold = threshold;
    s->bits_decoded = 0U;
    s->bits_measured = 0U;
    s->sync = 0xFFFFFFFFU;
    for (uint32_t i = 0U; i < 8U; ++i) {
        s->bytes[i] = 0U;
    }

    rx.receiving = 1U;
    rx.index = 0U;
    ResetVotes();
    rx.edge_bit = 0U;
    rx.edge_mask = 1U;
    rx.phase_q = edge * Q;
    rx.edges[0] = rx.phase_q;
    rx.period_q = BIT_Q;
    rx.threshold = threshold;
    rx.previous_error = 0;
}

static void EndFrame(uint32_t reason)
{
    volatile RxSnapshot *s = &rx_snapshots[work_slot];
    const uint32_t test = rx_diag.mode == RX_TEST_PATTERN;

    if (reason == FRAME_OK) {
        if (test) {
            ++rx_diag.good_patterns;
        } else {
            rx_diag.payload_valid = 0U;
            const uint32_t first = rx_detail.reference_valid == 0U;
            uint32_t matches = 1U;
            for (uint32_t i = 0U; i < RX_PAYLOAD_LENGTH; ++i) {
                const char ch = (char)s->bytes[i + 2U];
                rx_diag.payload[i] = ch;
                if (first) { rx_detail.first_payload[i] = ch; }
                else { matches &= ch == rx_detail.first_payload[i]; }
            }
            rx_detail.reference_valid = 1U;
            if (matches) { ++rx_detail.reference_matches; }
            else { ++rx_detail.reference_mismatches; }
            rx_diag.payload[RX_PAYLOAD_LENGTH] = '\0';
            rx_diag.payload_valid = 1U;
            ++rx_diag.valid_frames;
        }
        rx_diag.link_valid = 1U;
        ++rx_diag.message_sequence;
        rx.last_valid = rx.sample;
        rx.timed_out = 0U;
    } else if (test) {
        ++rx_diag.failed_patterns;
    } else {
        ++rx_diag.invalid_frames;
    }
    if (reason != FRAME_OK) { ++rx_detail.reject[reason]; }

    s->period_q5 = rx.period_q;
    s->reason = reason;
    s->good_count = test ? rx_diag.good_patterns : rx_diag.valid_frames;
    s->bad_count = test ? rx_diag.failed_patterns : rx_diag.invalid_frames;

    /* Publish by swapping slots. No frame-sized copy in the sample loop. */
    if (rx_capture.hold == 0U) {
        volatile uint32_t *slot = reason == FRAME_OK ?
            &rx_capture.accepted_slot : &rx_capture.rejected_slot;
        const uint32_t previous = *slot;
        __DMB();
        ++s->sequence;
        __DMB();
        *slot = work_slot;
        work_slot = (uint8_t)previous;
    }
    rx.receiving = 0U;
    rx.floor_min = 4095U;
    rx.floor_blocks = 0U;
}

static void Rx_AcquisitionLost(void)
{
    if (rx.receiving) {
        EndFrame(LOST_ACQUISITION);
    }
    Rx_Reset();
}

static void TrackEdge(uint32_t edge)
{
    const uint32_t q = edge * Q;
    const int32_t error = (int32_t)(q - rx.phase_q);
    const int32_t limit = (int32_t)(rx.period_q / 4U);
    const uint32_t i = rx.index;
    if (i == rx.edge_bit || rx.window_count != 0U || error < -limit || error > limit) {
        return;
    }

    if (i < 8U) {
        if (rx.active != ((i & 1U) == 0U)) { return; }
        rx.edges[i] = q;
        rx.edge_mask |= (uint8_t)(1U << i);
        rx.phase_q += (uint32_t)(error / 2);
        if ((i & 1U) == 0U) {
            const uint32_t candidate = (q - rx.edges[0]) / i;
            if (candidate >= MIN_BIT_Q && candidate <= MAX_BIT_Q) {
                rx.period_q = candidate;
            }
        }
    } else {
        const volatile RxSnapshot *s = &rx_snapshots[work_slot];
        if (rx.active == s->decision[i - 1U]) { return; }

        /* The period stays fixed. Two agreeing residuals can trim phase. */
        const int32_t deadband = (int32_t)(BLOCK_Q / 2U);
        const int32_t step_limit = (int32_t)(rx.period_q / 16U);
        const int32_t previous = rx.previous_error;

        if ((error >= deadband && previous >= deadband) ||
            (error <= -deadband && previous <= -deadband)) {
            int32_t step = (error + previous) / 4;
            if (step > step_limit) { step = step_limit; }
            if (step < -step_limit) { step = -step_limit; }
            rx.phase_q += (uint32_t)step;
            ResetVotes();  /* Drop any left-shoulder votes from the old phase. */
            rx.previous_error = 0;
        } else {
            rx.previous_error = error;
        }
    }
    rx.edge_bit = (uint8_t)i;
}

static uint32_t FitPreamble(void)
{
    uint32_t weighted = 0U, weight = 0U, sum = 0U, count = 0U;

    /* Fit each edge polarity separately to reduce rise/fall delay bias. */
    for (uint32_t parity = 0U; parity < 2U; ++parity) {
        const uint32_t mask = 0x55U << parity;
        if ((rx.edge_mask & mask) == mask) {
            weighted += 3U * (rx.edges[6U + parity] - rx.edges[parity]) +
                        (rx.edges[4U + parity] - rx.edges[2U + parity]);
            weight += 20U;
        }
    }
    if (weight == 0U) { return 0U; }

    const uint32_t period = (weighted + weight / 2U) / weight;
    if (period < MIN_BIT_Q || period > MAX_BIT_Q) { return 0U; }

    for (uint32_t i = 0U; i < 8U; ++i) {
        if ((rx.edge_mask & (1U << i)) != 0U) {
            sum += (rx.edges[i] - rx.edges[0]) + (8U - i) * period;
            ++count;
        }
    }
    if (count < 7U) { return 0U; }

    rx.period_q = period;
    rx.phase_q = rx.edges[0] + sum / count - period; /* Bit advance adds one period. */
    rx_diag.bit_period_q5 = period;
    return 1U;
}

static void FinishPreamble(void)
{
    volatile RxSnapshot *s = &rx_snapshots[work_slot];
    uint32_t on = 4095U, off = 0U;

    for (uint32_t i = 0U; i < 8U; i += 2U) {
        if (s->activity[i] < on) { on = s->activity[i]; }
        if (s->activity[i + 1U] > off) { off = s->activity[i + 1U]; }
    }
    s->preamble_on = on;
    s->preamble_off = off;
    rx_diag.activity_on = on;
    rx_diag.activity_off = off;

    const uint32_t separated = on >= off + MIN_SEPARATION + off / 4U;
    if (separated) {
        rx.threshold = (uint16_t)(off + 3U * (on - off) / 8U);
        s->threshold = rx.threshold;
        rx_diag.decision_threshold = rx.threshold;
        s->bytes[0] = 0U;
        for (uint32_t i = 0U; i < 8U; ++i) {
            const uint32_t bit = s->activity[i] >= rx.threshold;
            s->decision[i] = (uint8_t)bit;
            s->bytes[0] |= (uint8_t)(bit << (7U - i));
        }
    }
    if (rx_diag.mode == RX_TEST_PATTERN) {
        rx_diag.pattern_bits = s->bytes[0];
        rx_diag.pattern_bit_count = 8U;
    }
    if (!separated) {
        EndFrame(BAD_SEPARATION);
    } else if (s->bytes[0] != 0xAAU) {
        EndFrame(BAD_PREAMBLE);
    } else if (!FitPreamble()) {
        EndFrame(BAD_TIMING);
    } else if (rx_diag.mode == RX_TEST_PATTERN) {
        EndFrame(FRAME_OK);
    }
}

static void FinishBit(void)
{
    volatile RxSnapshot *s = &rx_snapshots[work_slot];
    const uint32_t i = rx.index;
    const uint32_t n = rx.window_count;
    const uint32_t on = rx.window_on;

    s->bits_measured = i + 1U;
    s->activity[i] = n != 0U ? rx.windows[n / 2U] : 0U;
    s->votes[i] = (uint8_t)((n << 4) | on);
    s->decision[i] = 0xFFU;
    if (n < 8U) {
        EndFrame(SHORT_WINDOW);
        return;
    }
    uint32_t bit = 2U * on > n;
    if (i >= 8U && 3U * on > n && 3U * on < 2U * n) {
        /* Recover a disturbed center only if both shoulders support the
           same decision and the expanded window has a two-thirds majority. */
        if (rx.left_count == 0U || rx.right_count == 0U) {
            EndFrame(BAD_VOTE);
            return;
        }
        if (rx.left_on == rx.left_count && rx.right_on == rx.right_count &&
            3U * rx.wide_on >= 2U * rx.wide_count) {
            bit = 1U;
        } else if (rx.left_on == 0U && rx.right_on == 0U &&
                   3U * rx.wide_on <= rx.wide_count) {
            bit = 0U;
        } else {
            EndFrame(BAD_VOTE);
            return;
        }
        ++rx_detail.recovered_votes;
    }

    s->decision[i] = (uint8_t)bit;
    s->bytes[i / 8U] |= (uint8_t)(bit << (7U - i % 8U));
    s->bits_decoded = i + 1U;

    if (i == 7U) {
        FinishPreamble();
    } else if (i == 15U) {
        s->sync = s->bytes[1];
        if (s->sync != 0xD5U) {
            EndFrame(BAD_SYNC);
        }
    } else if (i == FRAME_BITS - 1U) {
        for (uint32_t j = 2U; j < 8U; ++j) {
            const uint8_t ch = s->bytes[j];
            if (ch < 0x20U || ch > 0x7EU) {
                EndFrame(BAD_ASCII);
                return;
            }
        }
        EndFrame(FRAME_OK);
    }
}

static void MeasureBit(uint16_t activity)
{
    const int32_t offset = (int32_t)(rx.sample * Q - rx.phase_q);
    const int32_t end = offset + (int32_t)BLOCK_Q;
    const int32_t shoulder = (int32_t)(rx.period_q / 10U);
    const int32_t from = 2 * shoulder;
    const int32_t to = (int32_t)rx.period_q - from;
    const int32_t last = (int32_t)rx.period_q - shoulder;
    const uint8_t high = activity >= rx.threshold;

    if (offset >= shoulder && end <= last) {
        if (offset >= from && end <= to && rx.window_count < MAX_WINDOWS) {
            uint32_t i = rx.window_count++;
            while (i != 0U && activity < rx.windows[i - 1U]) {
                rx.windows[i] = rx.windows[i - 1U];
                --i;
            }
            rx.windows[i] = activity;
            rx.window_on += high;
            ++rx.wide_count;
            rx.wide_on += high;
        } else if (offset < from) {
            ++rx.left_count;
            rx.left_on += high;
            ++rx.wide_count;
            rx.wide_on += high;
        } else {
            ++rx.right_count;
            rx.right_on += high;
            ++rx.wide_count;
            rx.wide_on += high;
        }
    }

    /* Early completion for settled bits. Collect the trailing shoulder only
       while an ambiguous body decision still needs corroboration. */
    const uint32_t votes = 3U * rx.window_on;
    const uint32_t ambiguous = rx.index >= 8U && votes > rx.window_count &&
                               votes < 2U * rx.window_count;
    if (end >= (ambiguous ? last : to)) {
        FinishBit();
        ++rx.index;
        rx.phase_q += rx.period_q;
        ResetVotes();
    }
}

static void UpdateEnvelope(uint16_t activity)
{
    if (!rx.receiving) {
        if (activity < rx.floor) { rx.floor = activity; }
        if (activity < rx.floor_min) { rx.floor_min = activity; }
        if (++rx.floor_blocks == FLOOR_BLOCKS) {
            if (rx_diag.mode != RX_DIAGNOSTIC || !rx.active) {
                rx.floor = rx.floor_min;
            }
            rx.floor_min = 4095U;
            rx.floor_blocks = 0U;
        }
    }

    const uint32_t margin = rx.floor / 2U > SEARCH_MARGIN ? rx.floor / 2U : SEARCH_MARGIN;
    const uint32_t search = rx.floor + margin;
    const uint32_t threshold = rx.receiving ? rx.threshold : search;
    rx_diag.search_threshold = search;

    /* Hysteresis and three of the last five 50 us windows. */
    const uint32_t high = activity >= (rx.active ? threshold - 4U : threshold);
    rx.high_windows = (uint8_t)(rx.high_windows + high - (rx.history >> 4));
    rx.history = (uint8_t)(((rx.history << 1) | high) & 31U);
    const uint32_t active = rx.high_windows >= 3U;

    const uint32_t idle = (rx_diag.mode == RX_TEST_PATTERN ? 3U : 12U) * BIT_SAMPLES;
    if (active == rx.active) {
        if (!active && !rx.idle_ready &&
            rx.sample - rx.idle_since >= idle + 2U * RX_BLOCK_SAMPLES) {
            rx.idle_ready = 1U;  /* Remain armed even if the sample counter wraps while idle. */
        }
        return;
    }
    rx.active = (uint8_t)active;
    rx_diag.carrier_active = active;

    const uint32_t edge = rx.sample + RX_BLOCK_SAMPLES / 2U - 2U * RX_BLOCK_SAMPLES;
    if (!active) { rx.idle_since = edge; rx.idle_ready = 0U; }
    if (rx.receiving) {
        TrackEdge(edge);
    } else if (active && rx_diag.mode != RX_DIAGNOSTIC) {
        if (rx.idle_ready || edge - rx.idle_since >= idle) {
            BeginFrame(edge, (uint16_t)search);
        }
    }
}

static void DiagnosticLevels(uint16_t activity)
{
    if (rx.high_windows == 5U) {
        rx_diag.activity_on = rx.seen_on ?
            (15U * rx_diag.activity_on + activity + 8U) / 16U : activity;
        rx.seen_on = 1U;
    } else if (rx.high_windows == 0U) {
        rx_diag.activity_off = rx.seen_off ?
            (15U * rx_diag.activity_off + activity + 8U) / 16U : activity;
        rx.seen_off = 1U;
    }
    rx_diag.decision_threshold = rx.seen_on && rx.seen_off &&
        rx_diag.activity_on >= rx_diag.activity_off + MIN_SEPARATION ?
        (rx_diag.activity_on + rx_diag.activity_off) / 2U : rx_diag.search_threshold;
}

static inline void SortPair(uint16_t *a, uint16_t *b)
{
    if (*a > *b) {
        const uint16_t t = *a;
        *a = *b;
        *b = t;
    }
}

static void Rx_Process(const uint16_t samples[RX_BLOCK_SAMPLES])
{
    uint16_t range[5];
    uint32_t sum = 0U;

    /* Five nominal carrier periods per block. The median period range
       suppresses an isolated spike without assuming a particular ADC bias. */
    for (uint32_t i = 0U; i < 5U; ++i) {
        uint16_t low = 4095U, high = 0U;
        for (uint32_t j = 0U; j < 5U; ++j) {
            const uint16_t value = samples[5U * i + j];
            if (value < low) { low = value; }
            if (value > high) { high = value; }
            sum += value;
        }
        if (low < rx.stats_min) { rx.stats_min = low; }
        if (high > rx.stats_max) { rx.stats_max = high; }
        range[i] = (uint16_t)((high - low) / 2U);
    }
    SortPair(&range[0], &range[1]);
    SortPair(&range[3], &range[4]);
    SortPair(&range[0], &range[3]);
    SortPair(&range[1], &range[4]);
    SortPair(&range[1], &range[2]);
    SortPair(&range[2], &range[3]);
    SortPair(&range[1], &range[2]);
    rx.stats_sum += sum;
    rx.stats_count += RX_BLOCK_SAMPLES;

    if (rx.stats_count == STATS_SAMPLES) {
        ++rx_diag.adc_sequence;
        rx_diag.adc_min = rx.stats_min;
        rx_diag.adc_max = rx.stats_max;
        rx_diag.adc_mean = (rx.stats_sum + STATS_SAMPLES / 2U) / STATS_SAMPLES;
        rx_diag.adc_pp = rx.stats_max - rx.stats_min;
        ++rx_diag.adc_sequence;
        rx.stats_count = 0U;
        rx.stats_sum = 0U;
        rx.stats_min = 4095U;
        rx.stats_max = 0U;
    }

    const uint16_t activity = range[2];
    UpdateEnvelope(activity);
    if (rx_diag.mode == RX_DIAGNOSTIC) {
        DiagnosticLevels(activity);
    } else {
        if (rx.receiving) { MeasureBit(activity); }
        if (!rx.timed_out && rx.sample - rx.last_valid >= STALE_SAMPLES) {
            ClearMessage();
            ++rx_diag.timeouts;
#if ENABLE_POWER_MEASUREMENT
            Peak_Reset();
#endif
            rx.timed_out = 1U;
        }
    }
    rx.sample += RX_BLOCK_SAMPLES;
}

#define TIMER_TICKS      (HCLK_HZ / RX_SAMPLE_HZ)
#define TICKS_PER_US     (HCLK_HZ / 8U / 1000000U)
#define DMA_EVENTS       (DMA_ISR_HTIF1 | DMA_ISR_TCIF1)
#define CARRIER_PIN      (1U << 12)  /* PB12 */
#define FRAME_PIN        (1U << 13)  /* PB13 */
#define LED_PIN          (1U << 13)  /* PC13, active low */

enum { ACQ_BOOT, ACQ_RUNNING, ACQ_CLOCK_FAULT, ACQ_ADC_FAULT };

static volatile uint16_t dma_samples[DMA_SAMPLES];
static uint32_t last_block_at;
static uint16_t retired;
static uint8_t next_half;

static uint32_t ElapsedUs(uint32_t start)
{
    return ((start - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk) / TICKS_PER_US;
}

static uint32_t Clock_Init(void)
{
    const uint32_t mask = RCC_CFGR_SWS | RCC_CFGR_PLLSRC | RCC_CFGR_PLLXTPRE |
                          RCC_CFGR_PLLMULL | RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2;
    const uint32_t expected = RCC_CFGR_SWS_PLL | RCC_CFGR_PLLSRC_HSE |
                              RCC_CFGR_PLLMULL9 | RCC_CFGR_PPRE1_DIV2;
    const uint32_t ready = RCC_CR_HSERDY | RCC_CR_PLLRDY;

    if (HSE_VALUE * 9U != HCLK_HZ || (RCC->CFGR & mask) != expected ||
        (RCC->CR & ready) != ready) {
        return 0U;
    }
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV6;
    SysTick->LOAD = SysTick_LOAD_RELOAD_Msk;
    SysTick->VAL = 0U;
    SysTick->CTRL = SysTick_CTRL_ENABLE_Msk;  /* Free-running HCLK/8 */
    return 1U;
}

static void GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN;
    (void)RCC->APB2ENR;
    /* PA0 analog, PA6 alternate-function push-pull. */
    GPIOA->CRL = (GPIOA->CRL & ~((0xFU << 0) | (0xFU << 24))) | (0xBU << 24);
    GPIOB->BSRR = (CARRIER_PIN | FRAME_PIN) << 16;
    GPIOB->CRH = (GPIOB->CRH & ~(0xFFU << 16)) | (0x22U << 16);
    GPIOC->BSRR = LED_PIN;
    GPIOC->CRH = (GPIOC->CRH & ~(0xFU << 20)) | (0x2U << 20);
}

static uint32_t Calibrate(uint32_t flag)
{
    ADC1->CR2 |= flag;
    const uint32_t at = SysTick->VAL;
    while ((ADC1->CR2 & flag) != 0U) {
        if (ElapsedUs(at) > 100U) {
            return 0U;
        }
    }
    return 1U;
}

static uint32_t Acquisition_Start(void)
{
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;

    TIM3->CR1 = 0U;
    TIM2->CR1 = 0U;
    TIM2->SMCR = 0U;
    ADC1->CR2 = 0U;
    DMA1_Channel1->CCR = 0U;
    DMA1->IFCR = DMA_IFCR_CTEIF1 | DMA_IFCR_CHTIF1 | DMA_IFCR_CTCIF1;

    TIM3->PSC = 0U;
    TIM3->ARR = TIMER_TICKS - 1U;             /* 143, 500 kHz update */
    TIM3->CCR1 = TIMER_TICKS / 2U;
    TIM3->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1;
    TIM3->CCER = TIM_CCER_CC1E;               /* PA6 scope output */
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR = 0U;
    TIM3->CR2 = TIM_CR2_MMS_1;                /* TRGO on update */

    TIM2->PSC = 0U;
    TIM2->ARR = 0xFFFFU;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;
    TIM2->SMCR = TIM_SMCR_TS_1 | TIM_SMCR_SMS; /* ITR2 = TIM3, external clock 1 */

    RCC->APB2RSTR |= RCC_APB2RSTR_ADC1RST;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_ADC1RST;
    ADC1->SMPR2 = ADC_SMPR2_SMP0_0;           /* IN0, 7.5 ADC cycles */
    ADC1->SQR1 = 0U;                          /* One regular conversion */
    ADC1->SQR3 = 0U;                          /* Rank 1 is IN0 */
    ADC1->CR2 = ADC_CR2_EXTSEL_2 | ADC_CR2_ADON; /* EXTSEL=100, TIM3 TRGO */

    const uint32_t power_at = SysTick->VAL;
    while (ElapsedUs(power_at) < 2U) {
        /* Wait for ADC power-up with the sample timer stopped. */
    }
    if (!Calibrate(ADC_CR2_RSTCAL) || !Calibrate(ADC_CR2_CAL)) {
        ADC1->CR2 = 0U;
        return 0U;
    }

    DMA1_Channel1->CPAR = (uint32_t)&ADC1->DR;
    DMA1_Channel1->CMAR = (uint32_t)dma_samples;
    DMA1_Channel1->CNDTR = DMA_SAMPLES;
    DMA1_Channel1->CCR = DMA_CCR1_MINC | DMA_CCR1_CIRC | DMA_CCR1_PSIZE_0 |
                         DMA_CCR1_MSIZE_0 | DMA_CCR1_PL | DMA_CCR1_EN;
    next_half = 0U;
    retired = 0U;
    ADC1->SR = 0U;
    ADC1->CR2 |= ADC_CR2_DMA | ADC_CR2_EXTTRIG;
    TIM2->CR1 = TIM_CR1_CEN;
    last_block_at = SysTick->VAL;
    TIM3->CR1 = TIM_CR1_CEN;
    return 1U;
}

static uint32_t Acquisition_Read(uint16_t block[RX_BLOCK_SAMPLES])
{
    const uint32_t flags = DMA1->ISR;
    const uint32_t expected = next_half ? DMA_ISR_TCIF1 : DMA_ISR_HTIF1;
    if ((flags & DMA_ISR_TEIF1) != 0U) { return DMA_FAULT; }
    if ((flags & DMA_EVENTS) == 0U) {
        return Acquisition_WaitStatus(ElapsedUs(last_block_at));
    }
    if ((flags & DMA_EVENTS) != expected) { return OVERRUN; }

    /* In this part of the trigger cycle, TIM2 must be one sample ahead of DMA. */
    const uint32_t phase = TIM3->CNT;
    if (phase < 24U || phase > 96U) {
        return Acquisition_WaitStatus(ElapsedUs(last_block_at));
    }
    const uint16_t triggered = (uint16_t)TIM2->CNT;
    const uint32_t remaining = DMA1_Channel1->CNDTR;
    const uint32_t phase_after = TIM3->CNT;
    if (phase_after < phase || phase_after > 108U) {
        return Acquisition_WaitStatus(ElapsedUs(last_block_at));
    }

    const uint32_t start = next_half * RX_BLOCK_SAMPLES;
    const uint32_t produced = (2U * DMA_SAMPLES - remaining - start) % DMA_SAMPLES;
    const uint32_t progress = Acquisition_Progress(produced, triggered, retired);
    if (progress != BLOCK_READY) { return progress; }

    DMA1->IFCR = next_half ? DMA_IFCR_CTCIF1 : DMA_IFCR_CHTIF1;
    __DMB();
    for (uint32_t i = 0U; i < RX_BLOCK_SAMPLES; ++i) {
        block[i] = dma_samples[start + i];
    }
    const uint32_t after = DMA1->ISR;
    if ((after & DMA_ISR_TEIF1) != 0U) { return DMA_FAULT; }
    if ((after & DMA_EVENTS) != 0U) { return OVERRUN; }

    const uint32_t slack = DMA_SAMPLES - produced;
    if (slack < rx_detail.min_dma_slack_samples) { rx_detail.min_dma_slack_samples = slack; }
    next_half ^= 1U;
    retired = (uint16_t)(retired + RX_BLOCK_SAMPLES);
    last_block_at = SysTick->VAL;
    return BLOCK_READY;
}

static void Indicators(void)
{
    static uint32_t last_message, frame_at, led_at;
    static uint8_t frame_on, led_on;

    GPIOB->BSRR = rx_diag.carrier_active ? CARRIER_PIN : CARRIER_PIN << 16;
    if (rx_diag.message_sequence != last_message) {
        frame_at = SysTick->VAL;
        frame_on = 1U;
        GPIOB->BSRR = FRAME_PIN;
        if (last_message == 0U || ElapsedUs(led_at) >= 160000U) {
            led_at = SysTick->VAL;
            led_on ^= 1U;
            GPIOC->BSRR = led_on ? LED_PIN << 16 : LED_PIN;
        }
        last_message = rx_diag.message_sequence;
    }
    if (frame_on && (ElapsedUs(frame_at) >= 2000U || rx_diag.link_valid == 0U)) {
        GPIOB->BSRR = FRAME_PIN << 16;
        frame_on = 0U;
    }
    if (led_on && rx_diag.link_valid == 0U) {
        GPIOC->BSRR = LED_PIN;
        led_on = 0U;
    }
}

#if ENABLE_LCD
static void ServiceLCD(void)
{
    const uint32_t start = DWT->CYCCNT;
    LCD_Service(start, rx_diag.payload, rx_diag.payload_valid, rx_diag.valid_frames);
    const uint32_t cycles = DWT->CYCCNT - start;
    if (cycles > rx_lcd.max_service_cycles) { rx_lcd.max_service_cycles = cycles; }
}
#endif

#if ENABLE_POWER_MEASUREMENT
static void Background(void)
{
    /* Leave time for one bounded power or LCD step before the next DMA event.
       Recheck the flag because DMA can advance between main's two reads. */
    const uint32_t left = DMA1_Channel1->CNDTR;
    const uint32_t slack = left > RX_BLOCK_SAMPLES ? left - RX_BLOCK_SAMPLES : left;
    if (slack < 9U || (DMA1->ISR & (DMA_EVENTS | DMA_ISR_TEIF1)) != 0U) { return; }

    const uint32_t at = DWT->CYCCNT;
#if ENABLE_LCD
    if (Power_Service(at) == 0U) { ServiceLCD(); }
#else
    (void)Power_Service(at);
#endif
    const uint32_t cycles = DWT->CYCCNT - at;
    if (cycles > rx_detail.max_aux_cycles) { rx_detail.max_aux_cycles = cycles; }
}
#endif

int main(void)
{
    uint16_t block[RX_BLOCK_SAMPLES];
    uint32_t retry_at = 0U;
    if (!Clock_Init()) {
        rx_diag.acquisition_status = ACQ_CLOCK_FAULT;
        for (;;) { __WFI(); }
    }
    GPIO_Init();
    Rx_Reset();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    rx_diag.sample_rate_hz = RX_SAMPLE_HZ;
#if ENABLE_POWER_MEASUREMENT
    Power_Init();
#endif
#if ENABLE_LCD
    LCD_Init(DWT->CYCCNT);
#endif

    for (;;) {
        if (rx_diag.acquisition_status == ACQ_ADC_FAULT && DWT->CYCCNT - retry_at < HCLK_HZ / 10U) {
#if ENABLE_LCD
            ServiceLCD();  /* ADC is stopped, so the fault can reach the display. */
#endif
            continue;
        }
        if (!Acquisition_Start()) {
            rx_diag.acquisition_status = ACQ_ADC_FAULT;
            retry_at = DWT->CYCCNT;
#if ENABLE_POWER_MEASUREMENT
            if (rx_power.status != POWER_LOST) { Power_Lost(); }
#endif
            continue;
        }
        rx_diag.acquisition_status = ACQ_RUNNING;

        uint32_t result;
        do {
            const uint32_t start_cycle = DWT->CYCCNT;
            result = Acquisition_Read(block);
            if (result == BLOCK_READY) {
                const uint32_t decode_at = DWT->CYCCNT;
                Rx_Process(block);
                const uint32_t decode_cycles = DWT->CYCCNT - decode_at;
                if (decode_cycles > rx_detail.max_decode_cycles) {
                    rx_detail.max_decode_cycles = decode_cycles;
                }
#if ENABLE_POWER_MEASUREMENT
                const uint32_t power_at = DWT->CYCCNT;
                Power_Accumulate(block);
                const uint32_t power_cycles = DWT->CYCCNT - power_at;
                if (power_cycles > rx_power.max_accumulate_cycles) {
                    rx_power.max_accumulate_cycles = power_cycles;
                }
#endif
                Indicators();

                const uint32_t cycles = DWT->CYCCNT - start_cycle;
                if (cycles > rx_diag.max_service_cycles) {
                    rx_diag.max_service_cycles = cycles;
                }
                if (cycles >= TIMER_TICKS * RX_BLOCK_SAMPLES) {
                    ++rx_detail.service_budget_hits;
                }
            }
#if ENABLE_POWER_MEASUREMENT
            if (result == NO_BLOCK) { Background(); }
#endif
        } while (result <= BLOCK_READY);

        if (result == DMA_FAULT) { ++rx_diag.dma_errors; }
        if (result == OVERRUN) { ++rx_diag.dma_overruns; }
        if (result == SAMPLE_LOSS) { ++rx_diag.missed_samples; }
        ++rx_diag.acquisition_restarts;
        Rx_AcquisitionLost();
#if ENABLE_POWER_MEASUREMENT
        Power_Lost();
#endif
        Indicators();
    }
}

/* RMS, received power and efficiency */
#if ENABLE_POWER_MEASUREMENT
#define POWER_SAMPLES (RX_SAMPLE_HZ / 1000U * POWER_INTERVAL_MS)
#define FULL_SCALE    4095U
#define STALE_CYCLES  ((HCLK_HZ / 1000U) * (POWER_INTERVAL_MS + 200U))
#define PEAK_DEPTH    25U
#if POWER_INTERVAL_MS < 4U || POWER_INTERVAL_MS > 1000U || POWER_INTERVAL_MS % 4U
#error Use a power interval of 4 to 1000 ms in multiples of 4 ms
#endif

volatile PowerDiagnostics rx_power;

typedef struct {
    uint64_t squares;
    uint32_t sum, count, clipped;
    uint32_t rejected_at_start, timeouts_at_start;
    uint8_t link_at_start;
} Moments;

typedef struct {
    uint32_t values[PEAK_DEPTH];
    uint32_t count, next, permille, ready;
} PeakHistory;

static PeakHistory peak;
static Moments live, completed;
static uint8_t step, output_config_ok;
static uint32_t published_at, mean_adc_q8, adc_rms_mv, load_rms_mv, output_uw;
static uint64_t variance_q8, adc_mv2_q8, load_mv2_q8;

static void Peak_Reset(void)
{
    peak.count = peak.next = peak.permille = peak.ready = 0U;
}

static void Peak_Push(uint32_t permille)
{
    peak.values[peak.next] = permille;
    if (++peak.next == PEAK_DEPTH) { peak.next = 0U; }
    if (peak.count < PEAK_DEPTH) { ++peak.count; }

    uint32_t max = 0U;
    for (uint32_t i = 0U; i < peak.count; ++i) {
        if (peak.values[i] > max) { max = peak.values[i]; }
    }
    peak.permille = max;
    peak.ready = 1U;
}

static uint64_t DivideRounded(uint64_t numerator, uint64_t denominator)
{
    return (numerator + denominator / 2U) / denominator;
}

/* Return rounded mV from mV^2 in Q8. Round once after integer square root. */
static uint32_t RmsMv(uint64_t square_q8)
{
    uint64_t bit = 1ULL << 34, root = 0U;
    for (; bit != 0U; bit >>= 2) {
        if (square_q8 >= root + bit) {
            square_q8 -= root + bit;
            root = (root >> 1) + bit;
        } else {
            root >>= 1;
        }
    }
    return (uint32_t)((root + 8U) >> 4);
}

void Power_Init(void)
{
    output_config_ok = ADC_REF_MV >= 2000U && ADC_REF_MV <= 3600U &&
                       RX_INV_GAIN_MILLI >= 100U && RX_INV_GAIN_MILLI <= 10000U &&
                       RX_LOAD_MOHM >= 100U && RX_LOAD_MOHM <= 1000000U;
    const uint64_t input = (uint64_t)TX_REF_MV * TX_REF_MA;
    rx_power.calibration_valid = RX_CALIBRATED == 1U && output_config_ok &&
                                  input >= 1000U && input <= 200000000U;
    rx_power.input_ref_uw = rx_power.calibration_valid ? (uint32_t)input : 0U;
    rx_power.status = output_config_ok ? POWER_WAIT : POWER_CONFIG;
}

static void PublishInvalid(uint32_t reason, uint32_t clipped)
{
    ++rx_power.sequence;
    rx_power.status = reason;
    rx_power.valid = 0U;
    rx_power.clipping = clipped != 0U;
    rx_power.clipped_samples = clipped;
    rx_power.over_100 = 0U;
    rx_power.mean_adc_q8 = rx_power.adc_rms_mv = rx_power.load_rms_mv = 0U;
    rx_power.output_uw = rx_power.efficiency_permille = 0U;
    ++rx_power.invalid_windows;
    ++rx_power.sequence;
}

void Power_Lost(void)
{
    live = (Moments){0};
    step = 0U;
    PublishInvalid(POWER_LOST, 0U);
}

void Power_Accumulate(const uint16_t block[RX_BLOCK_SAMPLES])
{
    uint32_t sum = 0U, squares = 0U, clipped = 0U;
    for (uint32_t i = 0U; i < RX_BLOCK_SAMPLES; ++i) {
        const uint32_t x = block[i];
        sum += x;
        squares += x * x;
        clipped += x <= 2U || x >= 4093U;
    }
    live.sum += sum;
    live.squares += squares;
    live.clipped += clipped;
    live.count += RX_BLOCK_SAMPLES;
    if (live.count != POWER_SAMPLES) { return; }

    if (step != 0U) { PublishInvalid(POWER_STALE, 0U); }
    completed = live;
    /* Capture link state at the boundary before the next window's samples. */
    live = (Moments){
        .rejected_at_start = rx_diag.invalid_frames,
        .timeouts_at_start = rx_diag.timeouts,
        .link_at_start = rx_diag.payload_valid != 0U
    };
    step = 1U;
}

uint32_t Power_Service(uint32_t now)
{
    if (step == 0U) {
        if (rx_power.valid != 0U && now - published_at > STALE_CYCLES) {
            PublishInvalid(POWER_STALE, 0U);
        }
        return 0U;
    }
    switch (step++) {
    case 1:
        if (!output_config_ok || completed.clipped != 0U) {
            PublishInvalid(output_config_ok ? POWER_CLIPPED : POWER_CONFIG, completed.clipped);
            step = 0U;
            break;
        }
        /* N*sum(x^2) - sum(x)^2 is exact. N <= 500000, each product fits
           in uint64_t. N is a multiple of 16, so N^2/256 is exact. */
        variance_q8 = DivideRounded(POWER_SAMPLES * completed.squares -
                                     (uint64_t)completed.sum * completed.sum,
                                     (uint64_t)POWER_SAMPLES * POWER_SAMPLES / 256U);
        break;
    case 2:
        mean_adc_q8 = (uint32_t)DivideRounded((uint64_t)completed.sum * 256U, POWER_SAMPLES);
        adc_mv2_q8 = DivideRounded(variance_q8 * ADC_REF_MV * ADC_REF_MV, FULL_SCALE * FULL_SCALE);
        break;
    case 3:
        load_mv2_q8 = DivideRounded(adc_mv2_q8 * RX_INV_GAIN_MILLI * RX_INV_GAIN_MILLI, 1000000U);
        break;
    case 4:
        output_uw = (uint32_t)DivideRounded(load_mv2_q8 * 1000U, 256U * RX_LOAD_MOHM);
        break;
    case 5:
        adc_rms_mv = RmsMv(adc_mv2_q8);
        break;
    case 6:
        load_rms_mv = RmsMv(load_mv2_q8);
        break;
    default: {
        const uint32_t input = rx_power.input_ref_uw;
        const uint32_t efficiency = input ? (uint32_t)DivideRounded((uint64_t)output_uw * 1000U, input) : 0U;
        ++rx_power.sequence;
        rx_power.mean_adc_q8 = mean_adc_q8;
        rx_power.adc_rms_mv = adc_rms_mv;
        rx_power.load_rms_mv = load_rms_mv;
        rx_power.output_uw = output_uw;
        rx_power.efficiency_permille = efficiency;
        rx_power.over_100 = input != 0U && output_uw > input;
        rx_power.clipping = rx_power.clipped_samples = 0U;
        rx_power.status = POWER_LIVE;
        rx_power.valid = 1U;
        ++rx_power.updates;
        if (rx_power.calibration_valid && !rx_power.over_100 &&
            completed.link_at_start && rx_diag.payload_valid &&
            completed.rejected_at_start == rx_diag.invalid_frames &&
            completed.timeouts_at_start == rx_diag.timeouts) {
            Peak_Push(efficiency);
        }
        ++rx_power.sequence;
        published_at = now;
        step = 0U;
        break;
    }
    }
    const uint32_t cycles = DWT->CYCCNT - now;
    if (cycles > rx_power.max_scale_cycles) { rx_power.max_scale_cycles = cycles; }
    return 1U;
}
#endif

/* Non-blocking I2C LCD */
#if ENABLE_LCD
#define CYCLES_US   (HCLK_HZ / 1000000U)
#define LCD_WIDTH   16U
#define LCD_SIZE    (2U * LCD_WIDTH)
#define SCL         (1U << 6)
#define SDA         (1U << 7)
#define PINS        (SCL | SDA)
#define RS          (1U << 0)
#define EN          (1U << 2)
#define BACKLIGHT   (1U << 3)
#define ERRORS      (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR | I2C_SR1_TIMEOUT)
#define BUS_TIMEOUT (1UL << 31)
#define BUS_STUCK   (1UL << 30)

enum { BUS_IDLE, BUS_START, BUS_ADDRESS, BUS_WRITE, BUS_STOP };
enum { REC_NONE, REC_RELEASED, REC_SDA_LOW, REC_SCL_LOW, REC_SCL_HIGH, REC_SDA_HIGH };
enum { SEND_INIT, SEND_CURSOR, SEND_DATA };

typedef struct { uint8_t value, nibbles; uint16_t delay_us; } InitCommand;

/* E low initially, then reset to known 4-bit state before normal commands. */
static const InitCommand init[] = {
    { 0x00, 0, 100 }, { 0x03, 1, 5000 }, { 0x03, 1, 200 },
    { 0x03, 1, 200 }, { 0x02, 1, 100 }, { 0x28, 2, 100 },
    { 0x08, 2, 100 }, { 0x01, 2, 2500 }, { 0x06, 2, 100 }, { 0x0C, 2, 100 }
};

volatile LCDDiagnostics rx_lcd;
static struct {
    uint32_t deadline, next_poll, bus_deadline, power_seq;
    uint8_t bus, recovery, init_index, byte_count, written, bytes[6];
    uint8_t received, message_valid, cursor, index, send_kind, dirty;
    char desired[LCD_SIZE], shown[LCD_SIZE], sent;
} lcd;

static uint32_t Due(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static void I2C_Pins(uint32_t config)
{
    GPIOB->CRL = (GPIOB->CRL & ~(0xFFU << 24)) | (config << 24);
}

static void I2C_Config(void)
{
    I2C_Pins(0xEEU);  /* PB6/PB7 AF open drain, 2 MHz output setting. */
    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0U;
    I2C1->CR2 = 36U;                      /* PCLK1 = 36 MHz. */
    I2C1->CCR = (36000000U + 2U * LCD_BUS_HZ - 1U) / (2U * LCD_BUS_HZ);
    I2C1->TRISE = 37U;                    /* Standard mode, 1000 ns. */
    I2C1->OAR1 = 1U << 14;
    I2C1->CR1 = I2C_CR1_PE;
}

void LCD_Init(uint32_t now)
{
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB1ENR;
    GPIOB->BSRR = PINS;
    /* I2C1 default PB6/PB7 mapping is intact since reset. */
    I2C_Config();
    lcd.deadline = now + 50000U * CYCLES_US;
    lcd.next_poll = now;
    lcd.power_seq = UINT32_MAX;
    lcd.cursor = LCD_SIZE;
}

static void I2C_Failed(uint32_t now, uint32_t flags)
{
    if (lcd.bus != BUS_IDLE && (flags & I2C_SR1_ARLO) == 0U) {
        I2C1->CR1 |= I2C_CR1_STOP;
    }
    I2C1->SR1 = 0U;
    lcd.bus = BUS_IDLE;
    lcd.recovery = REC_NONE;
    lcd.deadline = now + 500000U * CYCLES_US;
    rx_lcd.init_status = LCD_RETRY;
    rx_lcd.i2c_status = LCD_I2C_ERROR;
    rx_lcd.last_error = flags;
    ++rx_lcd.errors;
}

static void Recover(uint32_t now)
{
    const uint32_t lines = GPIOB->IDR & PINS;
    switch (lcd.recovery) {
    case REC_NONE:
        I2C1->CR1 = 0U;
        GPIOB->BSRR = PINS;
        I2C_Pins(0x66U);   /* GPIO open drain for the ES096 BUSY workaround. */
        break;
    case REC_RELEASED:
        if (lines != PINS) { I2C_Failed(now, BUS_STUCK); return; }
        GPIOB->BSRR = SDA << 16;
        break;
    case REC_SDA_LOW:
        if (lines != SCL) { I2C_Failed(now, BUS_STUCK); return; }
        GPIOB->BSRR = SCL << 16;
        break;
    case REC_SCL_LOW:
        if (lines != 0U) { I2C_Failed(now, BUS_STUCK); return; }
        GPIOB->BSRR = SCL;
        break;
    case REC_SCL_HIGH:
        if (lines != SCL) { I2C_Failed(now, BUS_STUCK); return; }
        GPIOB->BSRR = SDA;
        break;
    default:
        if (lines != PINS) { I2C_Failed(now, BUS_STUCK); return; }
        I2C_Config();
        lcd.recovery = REC_NONE;
        lcd.init_index = 0U;
        lcd.cursor = LCD_SIZE;
        for (uint32_t i = 0U; i < LCD_SIZE; ++i) { lcd.shown[i] = '\0'; }
        rx_lcd.init_status = LCD_INITIALIZING;
        rx_lcd.i2c_status = LCD_I2C_IDLE;
        ++rx_lcd.recoveries;
        lcd.deadline = now + 50000U * CYCLES_US;
        return;
    }
    ++lcd.recovery;
    lcd.deadline = now + 5U * CYCLES_US;
}

static void EncodeNibble(uint8_t *bytes, uint32_t nibble, uint32_t rs)
{
    const uint8_t value = (uint8_t)((nibble << 4) | BACKLIGHT | rs);
    bytes[0] = value;
    bytes[1] = (uint8_t)(value | EN);
    bytes[2] = value;
}

static void Send(uint32_t now, uint32_t value, uint32_t nibbles, uint32_t kind)
{
    lcd.written = 0U;
    lcd.send_kind = (uint8_t)kind;
    if (nibbles == 0U) { lcd.bytes[0] = BACKLIGHT; lcd.byte_count = 1U; }
    else if (nibbles == 1U) { EncodeNibble(lcd.bytes, value, 0U); lcd.byte_count = 3U; }
    else {
        const uint32_t rs = kind == SEND_DATA ? RS : 0U;
        EncodeNibble(lcd.bytes, value >> 4, rs);
        EncodeNibble(lcd.bytes + 3, value & 0xFU, rs);
        lcd.byte_count = 6U;
    }
    lcd.bus_deadline = now + 3000U * CYCLES_US;
    lcd.bus = BUS_START;
    rx_lcd.i2c_status = LCD_I2C_BUSY;
}

static void I2C_Step(uint32_t now)
{
    const uint32_t status = I2C1->SR1;
    if ((status & ERRORS) != 0U) { I2C_Failed(now, status & ERRORS); return; }
    if (Due(now, lcd.bus_deadline)) { I2C_Failed(now, BUS_TIMEOUT); return; }
    switch (lcd.bus) {
    case BUS_START:
        if ((status & I2C_SR1_SB) != 0U) {
            I2C1->DR = LCD_I2C_ADDRESS << 1;
            lcd.bus = BUS_ADDRESS;
        } else if ((I2C1->SR2 & I2C_SR2_BUSY) == 0U && (GPIOB->IDR & PINS) == PINS &&
                   (I2C1->CR1 & I2C_CR1_START) == 0U) {
            I2C1->CR1 |= I2C_CR1_START;
        }
        break;
    case BUS_ADDRESS:
        if ((status & I2C_SR1_ADDR) != 0U) {
            (void)I2C1->SR2;   /* SR1 then SR2 clears ADDR. */
            I2C1->DR = lcd.bytes[lcd.written++];
            lcd.bus = BUS_WRITE;
        }
        break;
    case BUS_WRITE:
        if (lcd.written < lcd.byte_count) {
            if ((status & I2C_SR1_TXE) != 0U) { I2C1->DR = lcd.bytes[lcd.written++]; }
        } else if ((status & I2C_SR1_BTF) != 0U) {
            I2C1->CR1 |= I2C_CR1_STOP;
            lcd.bus = BUS_STOP;
        }
        break;
    default:
        if ((I2C1->SR2 & I2C_SR2_BUSY) != 0U) { return; }
        lcd.bus = BUS_IDLE;
        rx_lcd.i2c_status = LCD_I2C_IDLE;
        if (lcd.send_kind == SEND_INIT) {
            lcd.deadline = now + init[lcd.init_index++].delay_us * CYCLES_US;
        } else if (lcd.send_kind == SEND_CURSOR) {
            lcd.cursor = lcd.index;
        } else {
            lcd.shown[lcd.index] = lcd.sent;
            lcd.cursor = lcd.index == LCD_WIDTH - 1U ? LCD_SIZE : (uint8_t)(lcd.index + 1U);
            lcd.dirty = 1U;
        }
        break;
    }
}

static void LineText(char *line, const char *label)
{
    uint32_t i = 0U;
    while (i < LCD_WIDTH && label[i] != '\0') { line[i] = label[i]; ++i; }
    while (i < LCD_WIDTH) { line[i++] = ' '; }
}

static void RenderPower(char *line, uint32_t link_valid)
{
    if (!link_valid || !peak.ready) {
        if (!rx_power.valid && rx_power.status != POWER_WAIT) { LineText(line, "Power: N/A"); }
        else if (!rx_power.calibration_valid) { LineText(line, "Eff: Uncal."); }
        else if (link_valid && rx_power.over_100) { LineText(line, "Eff: >100% ERR"); }
        else { LineText(line, "Est Peak --"); }
        return;
    }

    const uint32_t value = peak.permille;
    LineText(line, "Est Peak ");
    uint32_t i = 9U;
    if (value >= 1000U) { line[i++] = '1'; }
    if (value >= 100U) { line[i++] = (char)('0' + value / 100U % 10U); }
    line[i++] = (char)('0' + value / 10U % 10U);
    line[i++] = '.';
    line[i++] = (char)('0' + value % 10U);
    line[i] = '%';
}

void LCD_Service(uint32_t now, const volatile char *payload, uint32_t valid,
                 uint32_t accepted_frames)
{
    if (!Due(now, lcd.next_poll)) { return; }
    lcd.next_poll = now + 8U * CYCLES_US;
    if (lcd.bus != BUS_IDLE) { I2C_Step(now); return; }
    if (!Due(now, lcd.deadline)) { return; }
    if (rx_lcd.init_status == LCD_RETRY) { Recover(now); return; }
    if (rx_lcd.init_status == LCD_INITIALIZING) {
        if (lcd.init_index < sizeof(init) / sizeof(init[0])) {
            const InitCommand *c = &init[lcd.init_index];
            Send(now, c->value, c->nibbles, SEND_INIT);
            return;
        }
        rx_lcd.init_status = LCD_READY;
    }
    lcd.deadline = now;  /* Keep signed deadline comparisons across CYCCNT wrap. */
    if (accepted_frames != 0U) { lcd.received = 1U; }
    if (valid != 0U) {
        if (!lcd.message_valid) { LineText(lcd.desired, "RX: "); }
        for (uint32_t i = 0U; i < 6U; ++i) { lcd.desired[4U + i] = payload[i]; }
        lcd.received = 1U;
    } else if (lcd.message_valid || lcd.desired[0] == '\0' ||
               (lcd.received && lcd.desired[0] == 'W')) {
        LineText(lcd.desired, lcd.received ? "No valid data" : "Waiting for RX");
    }
    if (lcd.power_seq != rx_power.sequence || lcd.message_valid != valid) {
        RenderPower(lcd.desired + LCD_WIDTH, valid);
        lcd.power_seq = rx_power.sequence;
    }
    lcd.message_valid = (uint8_t)valid;

    for (uint32_t i = 0U; i < LCD_SIZE; ++i) {
        if (lcd.desired[i] == lcd.shown[i]) { continue; }
        lcd.index = (uint8_t)i;
        if (i == lcd.cursor) {
            lcd.sent = lcd.desired[i];
            Send(now, (uint8_t)lcd.sent, 2U, SEND_DATA);
        } else {
            const uint32_t address = i < LCD_WIDTH ? i : 0x40U + i - LCD_WIDTH;
            Send(now, 0x80U | address, 2U, SEND_CURSOR);
        }
        return;
    }
    if (lcd.dirty) { ++rx_lcd.display_updates; lcd.dirty = 0U; }
}
#endif
