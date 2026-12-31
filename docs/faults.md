# Faults

Describes how faults are encoded in the Auriga CAN messages. The Auriga CAN messages are described in NER's Odyssey-definitions[https://github.com/Northeastern-Electric-Racing/Odyssey-Definitions/blob/capella-messages/can-messages/auriga.json].

Faults are given in two Auriga CAN messages:

| CAN ID | Fields |
|--------|--------|
| `0x200` | `gd_fault1`, `gd_fault2` |
| `0x204` | `gd_fault3`, `overtemp_fault`, `mcu_fault` |

`gd_fault3` is reserved for future use.

Gate Driver faults
| bits 31-28 | bits 27-0 | 
|------------|-----------|
| Gate Driver ID | Fault Code |

`gd_fault1`:`
| Fault | Location | Description | Code |
|-------|----------|-------------|------|
| DESAT_FAULT | STATUS3[0] | Desaturation detected (overcurrent) | 0x0000001 |
| OC_FAULT | STATUS3[1] | Overcurrent on AI2/4/6 | 0x0000002 |
| SC_FAULT | STATUS3[2] | Short circuit on AI2/4/6 | 0x0000004 |
| PS_TSD_FAULT | Status3[5] | Power switch overtemperature on AI1/3/5 | 0x0000008 |
| VCEOV_FAULT | STATUS3[6] | VCE clamp triggered soft turn-off | 0x0000010 |
| GM_FAULT | Status3[14] | Gate voltage doesn't match the commanded state | 0x0000020 |
| UVLO1 | STATUS2[13] | Undervoltage on VCC1 | 0x0000040 |
| OVLO1 | STATUS2[12] | Overvoltage on VCC1 | 0x0000080 |
| UVLO2 | STATUS3[7] | Undervoltage on VCC2 | 0x0000100 |
| OVLO2 | STATUS3[8] | Overvoltage on VCC2 | 0x0000200 |
| UVLO3 | STATUS3[9] | Undervoltage on VEE2 | 0x0000400 |
| OVLO3 | STATUS3[10] | Overvoltage on VEE2 | 0x0000800 |
| VREG1_ILIMIT | STATUS2[10] | VREG1 current limit triggered | 0x0001000 |
| VREG2_ILIMIT | STATUS3[3] | VREG2 current limit triggered | 0x0002000 |
| INT_REG_PRI | STATUS2[8] | Primary side internal rail under/overvoltage | 0x0004000 |
| INT_REG_SEC | STATUS3[13] | Secondary side internal rail under/overvoltage | 0x0008000 |
| GD_TWN_PRI | STATUS1[1] | Overtemperature warning | 0x0010000 |
| GD_TWN_SEC | STATUS4[13] | Overtemperature warning | 0x0020000 |
| GD_TSD_SEC | STATUS4[12] | Overtemperature shutdown | 0x0040000 |
| PWM_COMP_CHK | STATUS1[5] | Secondary side input doesn't match IN+ | 0x0080000 |
| STP_FAULT | STATUS2[11] | Shoot-through: IN+ and IN- are both high | 0x0100000 |
| SPI_FAULT | STATUS2[9] | Bad clock count or CRC mismatch | 0x0200000 |
| INT_COMM_PRI | STATUS2[7] | Communication failure between dies | 0x0400000 |
| INT_COMM_SEC | STATUS3[12] | Communication failure between dies | 0x0800000 |
| BIST_PRI | STATUS2[6] | Power-up self-test failed | 0x1000000 |
| BIST_SEC | STATUS4[8] | Power-up self-test failed | 0x2000000 |
| CLK_MON_PRI | STATUS2[5] | Clock mismatch | 0x4000000 |
| CLK_MON_SEC | STATUS4[7] | Clock mismatch | 0x8000000 |

`gd_fault2`:
| Fault | Location | Description | Code |
|-------|----------|-------------|------|
| CFG_CRC_PRI | STATUS2[4] | Configuration register changed unexpectedly | 0x010 |
| CFG_CRC_SEC | STATUS4[6] | Configuration register changed unexpectedly | 0x020 |
| TRIM_CRC_PRI | STATUS2[3] | Internal trim data corrupted | 0x040 |
| TRIM_CRC_SEC | STATUS4[5] | Internal trim data corrupted | 0x080 |
| ADC_FAULT | STATUS5[15] | VREF out of range, or PWM too fast for ADC (30kHz) | 0x100 |