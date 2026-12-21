# Receiver tests

## SNR for 50% packet reception

The table shows where each receiver decoded half the packets in a host simulation. The input was a 32-byte packet in white Gaussian noise at SF7 and 125 kHz. Lower values mean the decoder could recover the same packet with more noise.

| Receiver | CR 4/5 | CR 4/8 |
| --- | ---: | ---: |
| ESP32-S3 AIR14 | −10.4 dB | −11.1 dB |
| ESP32-C3 | +1.9 dB | +1.8 dB |
| ESP8266 | +2.1 dB | +2.1 dB |

Each point used 512 packets with random payloads, start times, phase and carrier offsets within ±15 kHz. The receivers searched for the 32-symbol preamble. A missed preamble counted as a lost packet. We interpolated between adjacent 0.5 dB steps and tested another 1,024 packets at each estimate.

| Correct payloads in the independent test | CR 4/5 | CR 4/8 |
| --- | ---: | ---: |
| ESP32-S3 AIR14 | 499 | 511 |
| ESP32-C3 | 541 | 471 |
| ESP8266 | 517 | 543 |

SNR refers to the generated signal and noise within 125 kHz. The simulation feeds IQ directly to the receiver code at 250 kS/s. It bypasses the analog front end, gain control and real-time CPU limits. The ESP8266 test uses a fixed input scale before its 4-bit quantizer. These results cannot predict sensitivity in dBm or range.

For continuous operation, provide cooling. The S3 boards reached 96–97 °C in bench tests. Firmware reports temperature without shutting down the radio.

## Recorded signals

A separate offline decoder recovered 66 of 106 real 32-byte packets and 85 of 114 six-byte packets at −14 ± 0.5 dB, SF7, 125 kHz and CR 4/8. It searched multiple frequency bands in recordings captured by an S3. The S3 firmware runs a different search.
