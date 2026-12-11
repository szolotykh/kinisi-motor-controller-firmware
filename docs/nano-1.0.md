# Nano 1.0 wiring and saved setup

Nano 1.0 reports model 1, hardware 0.3.1 through INIT. Build with
`pio run -e genericSTM32F405RG_v0_3_1`; the build selects `MP_V3_1`.
U603 is an 8 KiB FM24CL64B-GTR at 7-bit address 0x50. The STM32 accesses
it as a master on private I²C1, with PB8 as SCL and PB9 as SDA.
J102 uses separate I²C2 pins PB10 (SCL) and PB11 (SDA) for host commands.
USB retains PA9 VBUS sensing.

| Logical GPIO | J101 pad | STM32 pin | PCB net |
| ---: | ---: | --- | --- |
| 0 | 11 | PC0 | GPIO0 |
| 1 | 12 | PC1 | GPIO1 |
| 2 | 9 | PB5 | GPIO2 |
| 3 | 10 | PB4 | GPIO3 |
| 4 | 7 | PD2 | GPIO4 |
| 5 | 8 | PC12 | GPIO5 |
| 6 | 5 | PB13 | CAN2_TX |
| 7 | 6 | PB12 | CAN2_RX |
| 8 | 3 | PC10 | USART3_TX |
| 9 | 4 | PC11 | USART3_RX |

Protocol 2.27 adds explicit Save on Nano. Initialize the desired platform,
apply channel settings and PWM frequency, then send `SAVE_CONFIGURATION`.
ACK confirms the committed record. Cold boot restores geometry, wheel orientation,
motor direction, encoder resolution and reversal, and PWM frequency. The motors
remain stopped until a fresh command. A reconnect retains running edits.
Use `GET_CONFIGURATION_FIELD` for running settings and `GET_PWM_FREQUENCY`
for the current frequency. A missing or unreadable U603 leaves an unconfigured
cold boot available for manual setup; saving an initialized setup reports
`SENSOR_NOT_AVAILABLE`. A failed journal commit reports `INTERNAL_ERROR`.
See [startup and journal behavior](initialization.md#saved-configuration-at-startup).
