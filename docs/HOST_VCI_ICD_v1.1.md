# Host–VCI Binary Interface Control Document (ICD v1.1 — Locked)

**Status:** Locked (`v1.1`)  
**Last Updated:** 2026-12-02  
**Applies To:** ESP32-OBD-VCI Firmware & Host Diagnostic Application (over BT Classic SPP Ch 1, BLE GATT NUS, and USB-UART0)

---

## 1. Binary Wire Envelope (`SYS-032`)

All packets are little-endian unless explicitly noted:

```text
[ SOF (2B: 0xAA55) | Msg_Type (1B) | CLL_ID (1B) | COP_ID (1B) | Status (1B) | Payload_Len (2B) | Payload (0..4103B) | CRC16-CCITT (2B) ]
```

- **CRC16-CCITT:** Computed over `Msg_Type` through end of `Payload` (`Polynomial = 0x1021`, `Init = 0xFFFF`).
- **Universal 11-bit / 29-bit `IDE` Flag:** Bit 31 (`0x80000000`) = `0` (11-bit Standard), `1` (29-bit Extended) across `SET_FILTER (0x21)` (`Pattern_ID` & `Mask_ID`; set Bit 31 = `1` in `Mask_ID` to enforce `IDE`), `START_COM_PRIMITIVE (0x30)` (`CAN_ID`), `PDU_IT_RESULT (0x81)` (`RX_CAN_or_ECU_ID`), and `CP_Can*Id` ComParams.

---

## 2. Message Opcodes (`Msg_Type`)

| `Msg_Type` | Direction | Name | `CLL_ID` | `COP_ID` | Payload & `0x80` ACK Format |
| :---: | :---: | :--- | :---: | :---: | :--- |
| `0x01` | Host $\rightarrow$ VCI | `MOD_GET_VERSION` *(Pre-Auth Allowed)* | `0x00` | `0x00` | Req: Empty (0 B).<br>ACK: `[Vendor(8B ASCII NUL-pad) \| SN(12B ASCII NUL-pad) \| HW_Ver(3B: Maj/Min/Pat) \| FW_Ver(3B: Maj/Min/Pat) \| BD_ADDR(6B Big-Endian) \| UID_Len(1B) \| Controller_UID(UID_Len B MSB-first)]` (`SYS-043`). |
| `0x02` | Host $\rightarrow$ VCI | `MOD_IOCTL` | `0x00` or `01–08` | `0x00` | `[IoCtl_ID(2B) \| Opt_Param(0..4B)]`:<br>• `0x0001` `ReadVBATT` $\rightarrow$ `[VBATT_mV(4B)]`<br>• `0x0002` `GetCableID` $\rightarrow$ `[Cable_ID(4B)]`<br>• `0x0003` `IOCTL_FAST_INIT`: Req `[StartComm_Data(0..4B)]` (default `0x81`) $\rightarrow$ ACK `[KB1(1B) \| KB2(1B)]`<br>• `0x0004` `IOCTL_FIVE_BAUD_INIT`: Req `[Target_Addr(0..1B)]` (default `CP_EcuAddress`) $\rightarrow$ ACK `[KB1(1B) \| KB2(1B) \| Detected_Baud(4B uint32)]`. |
| `0x03` | Host $\rightarrow$ VCI | `AUTH_START` *(Pre-Auth Allowed)* | `0x00` | `0x00` | Req: `[Host_Nonce(16B)]`.<br>ACK: `[VCI_Nonce(16B) \| VCI_MAC(32B)]` (48 B), `VCI_MAC = HMAC-SHA256(K_device, Host_Nonce \|\| VCI_Nonce \|\| Controller_UID)` (`SYS-061`). |
| `0x04` | Host $\rightarrow$ VCI | `AUTH_CHECK` *(Pre-Auth Allowed)* | `0x00` | `0x00` | Req: `[Host_MAC(32B)]`, `Host_MAC = HMAC-SHA256(K_device, VCI_Nonce \|\| Host_Nonce \|\| Controller_UID)`.<br>ACK: Status `0x00` (0 B, unlocked); Fail 1–2: Status `0x05` + `[Remaining_Attempts(1B)]`; Fail 3 / locked: Status `0x08` + `[Lockout_Remaining_sec(2B uint16)]`. |
| `0x05` | Host $\rightarrow$ VCI | `GET_STATUS` | `0x00–0x08` | `0x00–0xFF` | Req: Empty (0 B).<br>ACK: `[D-PDU_Status_Code(2B) \| Timestamp_us(4B)]`. |
| `0x10` | Host $\rightarrow$ VCI | `CLL_CREATE` | `0x01–0x08` | `0x00` | `[Protocol_ID(1B): 0x01=OBD_CAN, 0x02=UDS_CAN, 0x03=KWP_KLINE, 0x04=ISO9141_KLINE, 0x05=KWP_CAN]`. |
| `0x11` | Host $\rightarrow$ VCI | `CLL_CONNECT` | `0x01–0x08` | `0x00` | Empty (0 B). Locks `CP_Baudrate` & activates CLL (`0x8001 CLL_ONLINE`). |
| `0x12` | Host $\rightarrow$ VCI | `CLL_DISCONNECT` | `0x01–0x08` | `0x00` | Empty (0 B). Stops keep-alives & transitions CLL to `0x8000 CLL_OFFLINE`. |
| `0x13` | Host $\rightarrow$ VCI | `CLL_DESTROY` | `0x01–0x08` | `0x00` | Empty (0 B). Frees CLL slot and its dynamic filter slots. |
| `0x20` | Host $\rightarrow$ VCI | `SET_COM_PARAM` | `0x01–0x08` | `0x00` | `[Param_ID(2B) \| Param_Value(4B uint32)]`. |
| `0x21` | Host $\rightarrow$ VCI | `SET_FILTER` | `0x01–0x08` | `0x00` | `[Filter_Num(1B: 0..15) \| Filter_Type(1B: 0=Disable, 1=Pass) \| Mask_ID(4B) \| Pattern_ID(4B)]`. |
| `0x22` | Host $\rightarrow$ VCI | `GET_COM_PARAM` | `0x01–0x08` | `0x00` | Req: `[Param_ID(2B)]`. ACK: `[Param_ID(2B) \| Param_Value(4B uint32)]`. |
| `0x30` | Host $\rightarrow$ VCI | `START_COM_PRIMITIVE` | `0x01–0x08` | `0x01–0xFF` | `[Prim_Type(1B: 1=Send, 2=SendRecv) \| NumSend(1B: 0=Inf) \| NumRecv(1B: 0xFF=Multi) \| Cycle_ms(2B) \| CAN_ID(4B) \| N-PDU(1..4095B)]`. |
| `0x31` | Host $\rightarrow$ VCI | `CANCEL_COM_PRIMITIVE` | `0x01–0x08` | `0x01–0xFF` | Empty (0 B). Aborts specified `COP_ID` (`0xFF` = cancel all on CLL). |
| `0x70` | Host $\rightarrow$ VCI | `FOTA_BEGIN` | `0x00` | `0x00` | Req: `[Image_Size(4B) \| SVN(2B)]`. ACK: `[Max_Chunk_Size(2B) \| Max_Slot_Size(4B)]`. |
| `0x71` | Host $\rightarrow$ VCI | `FOTA_DATA` | `0x00` | `0x00` | Req: `[Offset(4B) \| Chunk(<=1024B)]`. ACK: `[Next_Expected_Offset(4B)]`; `0x06` (`FOTA_OFFSET`) or `0x07` (`FOTA_FLASH`) on error. |
| `0x72` | Host $\rightarrow$ VCI | `FOTA_VERIFY` | `0x00` | `0x00` | Req: `[ECDSA_Sig(64B) \| SHA256(32B)]`. Sends `0x80` ACK (`0x00`), waits **500 ms**, then reboots. |
| `0x73` | Host $\rightarrow$ VCI | `FOTA_ABORT` | `0x00` | `0x00` | Empty (0 B). Cancels staging & restores Blue LED without dropping BT session. |
| `0x80` | VCI $\rightarrow$ Host | `CMD_ACK_NACK` ($\le 20$ ms) | Echoed | Echoed | `[Echo_Msg_Type(1B) \| Opt_Return_Data(0..64B)]`. Header `Status` byte per Section 4. |
| `0x81` | VCI $\rightarrow$ Host | `PDU_IT_RESULT` | `0x01–0x08` | `0x01–0xFF` | `[RX_Timestamp_us(4B) \| RX_CAN_or_ECU_ID(4B) \| Extra_Addr_Info(1B) \| N-PDU(1..4095B)]`. |
| `0x82` | VCI $\rightarrow$ Host | `PDU_IT_STATUS` | `0x01–0x08` | `0x00–0xFF` | `[Event_Timestamp_us(4B) \| D-PDU_Status_Code(2B)]`. |
| `0x83` | VCI $\rightarrow$ Host | `PDU_IT_ERROR` | `0x00–0x08` | `0x00–0xFF` | `[Error_Timestamp_us(4B) \| D-PDU_Error_Code(2B) \| Vendor_SubCode(2B)]`. |

---

## 3. Configurable ISO 22900-2 ComParams (`SET_COM_PARAM 0x20` / `GET_COM_PARAM 0x22`)

| `Param_ID` | ComParam Name | Applies To | Default | Valid Range |
| :---: | :--- | :---: | :--- | :--- |
| `0x0001` | `CP_Baudrate` | CAN / K-Line | `500000` (CAN) / `10400` (K-Line) | CAN: `250000`, `500000`; K-Line: `9600`, `10400` |
| `0x0002` | `CP_AddressingMode` | CAN | `0` (11b Normal) | `0`=11b Normal, `1`=29b Normal Fixed, `2`=11b Extended, `3`=11b Mixed, `4`=29b Mixed |
| `0x0003` | `CP_CanPhysReqId` | CAN | `0x7E0` | 11b: `0x001–0x7FF`; 29b: Bit 31 set |
| `0x0004` | `CP_CanFuncReqId` | CAN | `0x7DF` | 11b: `0x001–0x7FF`; 29b: Bit 31 set |
| `0x0005` | `CP_CanRespUSDTId` | CAN | `0x7E8` | 11b: `0x001–0x7FF`; 29b: Bit 31 set |
| `0x0006` | `CP_CanFillerByteHandling` | CAN | `1` (Enabled) | `0`=Variable DLC, `1`=Fixed DLC=8 |
| `0x0007` | `CP_CanFillerByte` | CAN | `0xCC` | `0x00–0xFF` |
| `0x0008` | `CP_CanPhysReqExtAddr` | CAN (Ext/Mixed) | `0x00` | `0x00–0xFF` |
| `0x0009` | `CP_CanRespUSDTExtAddr` | CAN (Ext/Mixed) | `0x00` | `0x00–0xFF` |
| `0x000A` | `CP_CanFuncReqExtAddr` | CAN (Ext/Mixed) | `0x00` | `0x00–0xFF` |
| `0x0010` | `CP_As` | CAN | `25 ms` | `5 – 1,000 ms` |
| `0x0011` | `CP_Bs` | CAN | `75 ms` | `10 – 5,000 ms` |
| `0x0012` | `CP_Cr` | CAN | `150 ms` | `10 – 5,000 ms` |
| `0x0013` | `CP_BlockSize` | CAN (RX) | `0` | `0 – 255` |
| `0x0014` | `CP_StMin` | CAN (RX) | `0x00` (0 ms) | `0x00–0x7F`, `0xF1–0xF9` |
| `0x0015` | `CP_WftMax` | CAN (TX) | `16` | `0 – 255` |
| `0x0016` | `CP_BlockSizeOverride` | CAN (TX) | `0xFFFF` (Off) | `0–255` (`0xFFFF` = Obey ECU) |
| `0x0017` | `CP_StMinOverride` | CAN (TX) | `0xFFFF` (Off) | `0x00–0xF9` (`0xFFFF` = Obey ECU) |
| `0x0018` | `CP_Ar` | CAN | `25 ms` | `5 – 1,000 ms` |
| `0x0020` | `CP_P2Max` | All | `50 ms` | `10 – 5,000 ms` |
| `0x0021` | `CP_P2Star` | All | `5,000 ms` | `100 – 60,000 ms` |
| `0x0022` | `CP_P3Phys` | All | `50 ms` (`55 ms` KWP) | `0 – 5,000 ms` |
| `0x0023` | `CP_RC78Handling` | All | `2` (To Timeout) | `0`=Off, `1`=Inf, `2`=To Timeout |
| `0x0024` | `CP_RC78CompletionTimeout` | All | `25,000 ms` | `1,000 – 120,000 ms` |
| `0x0025` | `CP_P3Func` | All | `50 ms` | `0 – 5,000 ms` |
| `0x0030` | `CP_TesterPresentHandling` | All | `0` (Disabled) | `0`=Off, `1`=Enabled |
| `0x0031` | `CP_TesterPresentAddrMode` | CAN | `0` (Physical) | `0`=Physical, `1`=Functional |
| `0x0032` | `CP_TesterPresentCycleTime` | All | `2,000 ms` | `100 – 30,000 ms` |
| `0x0033` | `CP_TesterPresentReqRsp` | All | `0` (`0x3E 0x80`) | `0`=No Resp, `1`=Resp (`0x3E 0x00`) |
| `0x0034` | `CP_TesterPresentMessage` | All | `0x00803E02` | Packed `[Len(1B) \| B0 \| B1 \| B2]` |
| `0x0040` | `CP_EcuAddress` | K-Line | `0x33` | `0x00–0xFF` |
| `0x0041` | `CP_HeaderFormat` | K-Line | `0xC0` | `0x00–0xFF` (`0x68` ISO 9141) |
| `0x0042` | `CP_P1Max` | K-Line | `20 ms` | `1 – 50 ms` |
| `0x0043` | `CP_TesterAddress` | K-Line | `0xF1` | `0x00–0xFF` |
| `0x0044` | `CP_P4Min` | K-Line | `5 ms` | `0 – 20 ms` |
| `0x0045` | `CP_AppendHeader` | K-Line | `0` (Strip) | `0`=Strip, `1`=Append |
| `0x0046` | `CP_P2Min` | K-Line | `25 ms` | `0 – 100 ms` |
| `0x0047` | `CP_W1` | K-Line | `300 ms` | 5-Baud W1 timing |
| `0x0048` | `CP_W2` | K-Line | `20 ms` | 5-Baud W2 timing |
| `0x0049` | `CP_W3` | K-Line | `20 ms` | 5-Baud W3 timing |
| `0x004A` | `CP_W4` | K-Line | `30 ms` | 5-Baud W4 timing |
| `0x004B` | `CP_W5` | K-Line | `300 ms` | 5-Baud W5 timing |

---

## 4. Status, Error & Vendor Sub-Code Tables

### Synchronous `0x80` Header Status Byte
| Code | Symbolic Name | Meaning |
| :---: | :--- | :--- |
| `0x00` | `PDU_STATUS_NOERROR` | Accepted |
| `0x01` | `PDU_ERR_FCT_NOT_SUPPORTED` | Unsupported protocol, command, or IOCTL |
| `0x02` | `PDU_ERR_INVALID_PARAMETERS` | Out-of-range CAN ID, functional SF > 7B/6B, or invalid `Param_ID`/value |
| `0x03` | `PDU_ERR_CLL_CONNECTED` | Conflicting `CP_Baudrate` or 2nd K-Line CLL attempted |
| `0x04` | `PDU_ERR_COMM_PC_TO_VCI_OVERRUN` | CLL 4-slot queue full |
| `0x05` | `PDU_ERR_AUTH_REQUIRED` / `SIG_FAIL` | Unauthenticated session (`+[Remaining_Attempts(1B)]` on Auth fail 1–2) or invalid ECDSA signature |
| `0x06` | `PDU_ERR_FOTA_OFFSET` | Out-of-order `FOTA_DATA` offset |
| `0x07` | `PDU_ERR_FOTA_FLASH` | FOTA Flash write or image size error |
| `0x08` | `PDU_ERR_AUTH_LOCKED_OUT` | Auth locked out (`+[Lockout_Remaining_sec(2B uint16)]`) |

### `0x82` `PDU_IT_STATUS` & `0x05` `GET_STATUS` 16-bit Codes
- `0x8000` `CLL_OFFLINE` | `0x8001` `CLL_ONLINE` | `0x8002` `CLL_COMM_STARTED`
- `0x8010` `COP_IDLE` | `0x8011` `COP_EXECUTING` | `0x8012` `COP_FINISHED` | `0x8013` `COP_CANCELLED`

### `0x83` `PDU_IT_ERROR` 16-bit Error Codes & `Vendor_SubCode` (2B)
- **Error Codes:** `0x9001` `PDU_ERR_EVT_RX_TIMEOUT` | `0x9002` `PDU_ERR_EVT_RX_ERROR` | `0x9003` `PDU_ERR_EVT_PROT_ERR`
- **Vendor Sub-Codes:**
  - `0x0000` `NONE` | `0x0001` `CAN_BUS_OFF` | `0x0002` `CAN_N_AS` | `0x0003` `CAN_N_BS` | `0x0004` `CAN_N_CR`
  - `0x0005` `CAN_RX_OVFLW_DL` | `0x0006` `CAN_RX_OVFLW_CH` | `0x0007` `CAN_WRONG_SN`
  - `0x0008` `KLINE_CS_MISMATCH` | `0x0009` `KLINE_ECHO_COLLISION` | `0x000A` `KLINE_INIT_FAIL`
  - `0x000B` `WIRELESS_TX_OVERRUN` | `0x000C` `RC78_COMPLETION_TIMEOUT`
