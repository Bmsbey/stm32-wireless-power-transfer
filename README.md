# STM32 Wireless Power Transfer and Data Communication

Two STM32F103C8T6 boards use a single pair of coils to transfer power to an AC load and send data at 1000 bit/s. The transmitter switches the 100 kHz power carrier on and off to encode each bit. The receiver detects these changes across the load, so the data link needs no separate antenna.

![Transmitter and receiver breadboards with the coils mounted face to face](assets/test-setup.jpg)

## Hardware

- Transmitter: STM32F103C8T6 and DRV8833 H-bridge with a nominal 3 V inverter supply
- Coils: two custom air-core planar spirals, each hand-wound with 14 turns of 0.8 mm enamelled copper wire on a cardboard support
- Coil dimensions: approximately 30 mm inner diameter and 80 mm outer diameter, with a target inductance of 12 µH per coil
- Receiver: resistive AC load, ADC conditioning circuit, STM32F103C8T6 and 16x2 I2C LCD

## How It Works

The H-bridge reverses the current in the transmitter coil. The changing magnetic flux induces a voltage in the receiver coil through mutual inductance. With On-Off Keying (OOK), a one enables the carrier for 1 ms and a zero disables it for 1 ms. The transmitted bit pattern therefore also affects the average power delivered to the load.

Resonant inductive coupling was studied as a possible improvement. The prototype measurements did not verify resonance compensation.

## Firmware

- [Transmitter](firmware/EEE351_TX_OOK.c) uses TIM2 to generate complementary 100 kHz PWM on PA0 and PA1. The default mode sends a 0xAA preamble, a 0xD5 sync byte and six ASCII bytes, followed by a 16-bit idle interval. Each frame cycle takes 80 ms.
- [Receiver](firmware/RX.c) samples the conditioned signal on PA0 at 500 kS/s using ADC1 and DMA. It estimates the carrier-on and carrier-off levels, adapts the decision threshold and checks the preamble and sync byte before accepting the payload.

## Experimental Results

The prototype transferred power and successfully received ASCII data over the same inductive link. The [presentation](docs/presentation.pptx) reports **22–23% efficiency at 10 mm** coil separation and **40–41% at 3.5–4.0 mm**. Winding geometry also changed between tests, so the improvement cannot be attributed to spacing alone.

The highest separately observed reading was **51%**. This was a peak observation outside the two documented tests. The closer setup typically measured around 40% in the reported tests.

Efficiency compares AC load power with DC input power to the inverter. The microcontrollers and LCD were powered separately. The receiver estimates input power from configured voltage and current references, so those values must match the test conditions.

[Prototype with LCD](assets/prototype.jpg) · [Block diagram](docs/block-diagram.png) · [LTspice circuit topology](docs/ltspice-topology.png)

## Build

Open [EEE351_TX_OOK.uvprojx](firmware/EEE351_TX_OOK.uvprojx) and [EEE351_Rx.uvprojx](firmware/EEE351_Rx.uvprojx) separately in Keil µVision 5. Both projects use ARM CMSIS 6.3.0 and Keil STM32F1xx_DFP 2.4.1. Rebuild and flash each target to its own board. Both projects share the same build directories.

Before comparing power readings, check the calibration constants in RX.c. The firmware assumes a 5 Ω load, a 3 V supply and 62 mA average inverter current in ASCII mode. The LTspice diagram shows a nominal 10 Ω simulation load.

## Author

Developed individually by Burak Muhammed Saylaç for EE351 – Electromagnetics I at Bilkent University.
