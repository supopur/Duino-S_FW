# MaraProt v1 Protocol Specification

MaraProt v1 is the binary request/response protocol used by **Duino - S** (`F407PLC`) over **USB CDC**, **Ethernet TCP/IP** (port `5020`), **RS-485**, and a restricted subset over **HTTP** (Web HMI, see section 6). All multi-byte integers are **little-endian**.

Reference implementation:
- `Core/Inc/mara_prot.h`
- `Core/Src/mara_prot.c`
- `Core/Src/plc_hal.c`

---

## 1. Frame Format

Maximum payload size: `520` bytes (`PROT_MAX_PAYLOAD_BYTES`).  
Maximum frame size: `532` bytes (`10`-byte header + `520`-byte payload + `2`-byte CRC).

| Offset | Size | Field | Description |
| --- | --- | --- | --- |
| `0` | 1 | `magic0` | `0x4D` (`'M'`) |
| `1` | 1 | `magic1` | `0x50` (`'P'`) |
| `2` | 1 | `verFlags` | High nibble: protocol version `0x10` (v1). Low nibble flags: `0x01` = Response (`PROT_FLAG_RESPONSE`), `0x02` = Error (`PROT_FLAG_ERROR`), `0x04` = Legacy encrypted payload (`PROT_FLAG_ENCRYPTED`), `0x08` = Authenticated framing v2 (`PROT_FLAG_MAC`, section 5). `0x04` and `0x08` must not both be set. |
| `3` | 1 | `stationId` | Station address (`0x00` = P2P, `0xFF` = Broadcast, `1..247` = RS-485 unit ID). |
| `4` | 2 | `seqId` | Request sequence ID (`uint16_t`), echoed in response. |
| `6` | 1 | `opcode` | Command opcode (`ProtOpcode_t`). |
| `7` | 1 | `status` | Request: `0x00`. Response: `ProtStatus_t`. |
| `8` | 2 | `payloadLen` | Wire payload length in bytes (`uint16_t`, `0..520`). Under v2 framing (`0x08`), includes the `4`-byte `ctr` and `16`-byte `tag`, so plaintext is at most `500` bytes (`PROT_V2_MAX_PLAINTEXT_BYTES`). |
| `10` | `payloadLen` | `payload` | Command-specific payload bytes. |
| `10 + payloadLen` | 2 | `crc16` | CRC-16-CCITT (`poly = 0x1021`, `init = 0xFFFF`, no final XOR) computed over bytes `0 .. (9 + payloadLen)`. |

### Station ID Filtering
- On `PROT_TRANSPORT_RS485`: frames are processed only if `stationId == 0x00` (`PROT_STATION_P2P`), `stationId == 0xFF` (`PROT_STATION_BROADCAST`), or `stationId == transport.stationId`. Other frames are silently ignored.
  - `0xFF` (broadcast): every station executes the request and **none replies**, so the replies cannot collide.
  - `0x00` (point to point): executed and answered. Use it only with a single slave on the bus.
- On `PROT_TRANSPORT_USB_CDC` and `PROT_TRANSPORT_TCP_IP` (point-to-point): any `stationId` is accepted and answered.
- The unit's own station ID is `1..247`. `UNIT_CONFIG_SET` maps `0` and `248..255` to `1`.

### Frame Validation
Checks run in this order; a frame that fails one is not executed.
1. Station filter (RS-485 only, above).
2. CRC-16. On USB and TCP a mismatch is answered with `PROT_STATUS_ERR_CRC` (using the received `seqId` and `opcode`). On RS-485 it is dropped silently, because a corrupt frame may have been addressed to another station.
3. Frames with `PROT_FLAG_RESPONSE` set are dropped silently on every transport (a reply from another station, or an echo, is never executed as a request).
4. Protocol version: a high nibble other than `0x10` is answered with `PROT_STATUS_ERR_PARAM` on USB and TCP and dropped silently on RS-485.
5. Encryption and login (section 5).

### Receive Timing
- The parser resynchronises on `magic0 magic1`. A frame whose bytes stop arriving for `500` ms (`PROT_RX_GAP_TIMEOUT_MS`) is dropped, so a lost byte or a vanished client cannot swallow the following frames.
- The PLC answers one request at a time. Hosts should wait for each response (or its timeout) before sending the next request.

---

## 2. Status Codes (`ProtStatus_t`)

| Code | Name | Meaning |
| --- | --- | --- |
| `0x00` | `PROT_STATUS_OK` | Command succeeded (`PROT_FLAG_ERROR` clear). |
| `0x01` | `PROT_STATUS_ERR_CRC` | Frame CRC-16 mismatch or upload image CRC-32 mismatch. |
| `0x02` | `PROT_STATUS_ERR_OPCODE` | Unsupported opcode or unavailable hardware callback. |
| `0x03` | `PROT_STATUS_ERR_PARAM` | Invalid payload length, parameter, or MFLW image header. |
| `0x04` | `PROT_STATUS_ERR_BUSY` | Target busy. |
| `0x05` | `PROT_STATUS_ERR_STATE` | Invalid VM or upload state for the requested operation. |
| `0x06` | `PROT_STATUS_ERR_STORAGE` | EEPROM/storage write failure. |
| `0x07` | `PROT_STATUS_ERR_AUTH` | Login required, wrong proof, or no challenge outstanding (section 5). |

`PROT_STATUS_ERR_BUSY` is returned by `VM_UPLOAD_BEGIN` while another transport is uploading, by `ONEWIRE_SCAN` for a pin the program uses, and by `AUTH_VERIFY` during the failed-login lockout.

---

## 3. Transport Kinds (`ProtTransportKind_t`)

| Value | Name | Notes |
| --- | --- | --- |
| `0` | `PROT_TRANSPORT_USB_CDC` | USB Virtual COM port. |
| `1` | `PROT_TRANSPORT_TCP_IP` | Ethernet TCP server on port `5020` (10BASE-T). Default address: static `192.168.1.77`, mask `255.255.255.0`, gateway `192.168.1.1`; DHCP is selectable with `UNIT_CONFIG_SET`. Also reported by the HTTP transport. |
| `2` | `PROT_TRANSPORT_RS485` | Multidrop RS-485 serial bus. Default `115200` baud. |

USB CDC and Ethernet are mutually exclusive: the unit boots in one of the two modes (`UNIT_CONFIG_GET` byte `83` bit `1`).

### Sessions
Login state (section 5), the watch list and an upload in progress belong to a session:
- **TCP:** one client at a time. A new connection replaces the current one. Every accepted or closed connection ends the session: the next client starts logged out, with an empty watch list and an empty parser, and an upload in progress is aborted.
- **USB:** one session from power-up. It ends only when the password changes or the unit restarts.
- **RS-485:** one session per bus. The unit cannot tell masters apart: once a master has logged in, every master on the bus is treated as logged in.
- **HTTP:** no MaraProt session (section 6).

---

## 4. Opcodes (`ProtOpcode_t`)

### `0x01`: `PROT_OP_PING`
Connectivity and uptime check.
- **Request:** Optional `uint32_t echoVal` (4 bytes; defaults to `0` if omitted).
- **Response (`8` bytes):**
  - `[0..3]` `uint32_t echoVal`
  - `[4..7]` `uint32_t uptime_ms`

### `0x02`: `PROT_OP_GET_INFO`
Query device identity, transport MTU, loaded program metadata, and firmware capabilities.
- **Request:** Empty (`0` bytes).
- **Response (`48` bytes):**
  - `[0..1]` `uint16_t protoVersion` (`0x0001`)
  - `[2..3]` `uint16_t modelId`
  - `[4..7]` `uint32_t fwVersion`: `(major << 16) | (minor << 8) | patch`, e.g. `0x00010000` = 1.0.0
  - `[8]` `uint8_t transportKind` (`ProtTransportKind_t`)
  - `[9..10]` `uint16_t maxMtuBytes` (wire payload limit, e.g. `512`)
  - `[11]` `uint8_t vmState` (`VmState_t`)
  - `[12..15]` `uint32_t imagePayloadCrc32` (`0` if no valid image)
  - `[16..19]` `uint32_t projectHash` (`0` if no valid image)
  - `[20..43]` `char[24]` null-terminated model name (`"Duino - S"`)
  - `[44..47]` `uint32_t capabilities` bitmask:
    - `0x00000001` (`PROT_CAP_MAC_FRAMING`): authenticated framing v2 (section 5)
    - `0x00000002` (`PROT_CAP_UNIT_CFG_EXT`): extended unit configuration (`0x59`/`0x5A`)
    - `0x00000004` (`PROT_CAP_HTTP_ADMIN`): HTTP nonce + `X-Admin-Auth`

### `0x03`: `PROT_OP_AUTH_CHALLENGE`
Start a login. Allowed without login (and in plaintext even when v2 framing is active). See section 5.
- **Request:** Empty (`0` bytes).
- **Response (`17` bytes):**
  - `[0]` `uint8_t authRequired` (`1` = a password is set, `0` = no password)
  - `[1..16]` `uint8_t[16]` challenge (random)

### `0x04`: `PROT_OP_AUTH_VERIFY`
Finish a login and optionally negotiate authenticated framing v2. Allowed without login on unauthenticated/legacy sessions (once v2 is active, plaintext `AUTH_VERIFY` is rejected until logout or `ctr` exhaustion). See section 5.
- **Request (`32` or `33` bytes):**
  - `[0..31]` proof = `SHA-256(SHA-256(password || challenge) || challenge)`
  - `[32]` (optional) `uint8_t framingRequest`: `1` asks for authenticated framing v2; `0` or omitted keeps legacy framing.
- **Response (`1` or `2` bytes):**
  - Legacy session (`framingRequest != 1`, `reqLen == 32`, or no password set): `1` byte `[0] = 1`.
  - v2 active (`framingRequest == 1` and a password is set): `2` bytes `[0] = 1`, `[1] = 1`.
- Errors: `ERR_AUTH` for a wrong proof or when no challenge is outstanding, `ERR_BUSY` during the failed-login lockout, `ERR_PARAM` for a payload under `32` bytes. With no password set the request always succeeds as a legacy plaintext session (`[0] = 1`).

### `0x10`: `PROT_OP_VM_STATUS`
Query VM runtime state, E-STOP status, scan counters, and fault info.
- **Request:** Empty (`0` bytes).
- **Response (`32` bytes):**
  - `[0]` `uint8_t runState`
  - `[1]` `uint8_t estopActive`
  - `[2..3]` `uint16_t estopMask`
  - `[4..7]` `uint32_t scanCount`
  - `[8..27]` `uint32_t[5] threadActual_us` (threads 1..5 execution time in microseconds)
  - `[28..29]` `uint16_t lastFaultCode`
  - `[30..31]` `uint16_t lastFaultPc`

### `0x11`: `PROT_OP_VM_CONTROL`
Control VM execution or clear E-STOP/faults.
- **Request (`1` byte):**
  - `[0]` `uint8_t action`:
    - `0` (`PROT_CTRL_STOP`): Stop and reset VM
    - `1` (`PROT_CTRL_START`): Start VM
    - `2` (`PROT_CTRL_PAUSE`): Pause VM
    - `4` (`PROT_CTRL_ESTOP_TRIP`): Trip a software E-STOP (`estopMask` bit `15`); a running VM goes to `ESTOP`
    - `5` (`PROT_CTRL_ESTOP_RESET`): Clear E-STOP flags
    - `6` (`PROT_CTRL_CLEAR_FAULT`): Clear last fault code and set state to stopped
- **Response (`2` bytes):**
  - `[0]` `uint8_t runState` (`0` stopped, `1` running, `2` paused, `3` fault, `4` E-STOP)
  - `[1]` `uint8_t estopActive`
- `PROT_STATUS_ERR_STATE` if the VM refused the state change (for example START with no valid program). Unknown actions return `PROT_STATUS_ERR_PARAM`.

### `0x20`: `PROT_OP_VM_UPLOAD_BEGIN`
Begin uploading an `MFLW` bytecode image (stops VM and clears current valid-image flag).
- **Request (`8` bytes):**
  - `[0..3]` `uint32_t totalBytes` (`VM_HEADER_SIZE_BYTES .. VM_MAX_IMAGE_BYTES`)
  - `[4..7]` `uint32_t expectedCrc32` (CRC-32 over full image)
- **Response (`2` bytes):**
  - `[0..1]` `uint16_t maxChunkBytes`: `maxPlaintext - 4` (`maxMtuBytes - 4` in legacy sessions; `maxMtuBytes - 24` when authenticated framing v2 is active, e.g. `488` for a `512`-byte MTU)
- `PROT_STATUS_ERR_BUSY` while another transport has an upload in progress (all transports share one image buffer). The same transport may restart its own upload.
- An upload that receives no `UPLOAD_BEGIN` or `UPLOAD_CHUNK` for `10` s (`PROT_UPLOAD_IDLE_MS`), or whose TCP connection closes, is aborted: the VM stays `STOPPED` with no valid program until a complete upload commits. The program stored in EEPROM is overwritten chunk by chunk, so after an aborted upload the unit also boots with no program.

### `0x21`: `PROT_OP_VM_UPLOAD_CHUNK`
Write sequential bytecode chunk (idempotent retry supported if `offset < uploadNextOffset`).
- **Request (`4 + N` bytes):**
  - `[0..3]` `uint32_t offset`
  - `[4..4+N-1]` `uint8_t[N]` chunk bytes
- **Response (`4` bytes):**
  - `[0..3]` `uint32_t nextOffset`
- `PROT_STATUS_ERR_STATE` with no upload in progress or a payload under `5` bytes; `PROT_STATUS_ERR_PARAM` if `offset > nextOffset` or the chunk runs past `totalBytes`; `PROT_STATUS_ERR_STORAGE` if the EEPROM write failed (`nextOffset` does not advance, so the chunk can be resent).

### `0x22`: `PROT_OP_VM_UPLOAD_COMMIT`
Verify full image CRC-32, validate `MFLW` header/image, and optionally start VM.
- **Request (`0` or `1` byte):**
  - `[0]` (optional) `uint8_t autoStart` (`!= 0` starts VM immediately)
- **Response (`5` bytes):**
  - `[0..3]` `uint32_t payloadCrc32`
  - `[4]` `uint8_t runState`
- `PROT_STATUS_ERR_STATE` if not all bytes arrived, `PROT_STATUS_ERR_CRC` if the image CRC-32 does not match, `PROT_STATUS_ERR_PARAM` for any `MFLW` header or payload error. The upload ends in every case.

### `0x30`: `PROT_OP_WATCH_SUBSCRIBE`
Configure slot watch list (up to `256` slots in total, `PROT_MAX_WATCH_SLOTS` — fixed at `256` to fit the `64` KB CCMRAM budget across protocol instances; send more than one frame's worth in several frames with `mode = 1`, e.g. `<= 250` per frame in legacy or `<= 244` per frame in v2 at `512`-byte MTU).
- **Request (`3 + 2 * count` bytes):**
  - `[0]` `uint8_t mode`: `0` = replace list, `1` = append to existing list
  - `[1..2]` `uint16_t count`
  - `[3..]` `uint16_t[count]` slot IDs
- **Response (`4` bytes):**
  - `[0..1]` `uint16_t totalWatchCount`
  - `[2..3]` `uint16_t watchEpoch` (`1`)
- `PROT_STATUS_ERR_PARAM` if the list would exceed `256` slots or the payload is short.

### `0x31`: `PROT_OP_WATCH_POLL`
Poll subscribed slots that changed or are still owed to the host.
- **Request (`0`, `2` or `4` bytes):**
  - `[0..1]` (optional) `uint16_t ackEpoch`: the `newEpoch` of the last response received (`0` forces a full snapshot)
  - `[2..3]` (optional) `uint16_t maxBytes`, ignored (the response plaintext is capped at `maxMtuBytes`, or `maxMtuBytes - 20` under v2 framing)
- **Delivery:** a slot is sent when its value differs from the value last sent, or when it is owed. Every newly subscribed slot is owed once. When `ackEpoch` is `0` or does not match the current epoch (the host missed a response), every slot becomes owed. Slots that do not fit in one response stay owed and go out in the next polls, which start where the previous response stopped. A host that always acknowledges the last epoch it received therefore ends up with every current value.
- **Response (`6 + ...` bytes, capped at `maxMtuBytes` or `maxMtuBytes - 20` under v2):**
  - `[0..1]` `uint16_t newEpoch`
  - `[2]` `uint8_t runState`
  - `[3]` `uint8_t estopActive`
  - `[4..5]` `uint16_t emittedCount`
  - `[6..]` repeated `emittedCount` entries of `{ uint16_t slotId, uint8_t rawVal[slotSize] }`

### `0x32`: `PROT_OP_SLOT_READ_BATCH`
Read an arbitrary list of VM slots in one frame.
- **Request (`2 + 2 * count` bytes):**
  - `[0..1]` `uint16_t count`
  - `[2..]` `uint16_t[count]` slot IDs
- **Response (`2 + ...` bytes, capped at `maxMtuBytes` or `maxMtuBytes - 20` under v2):**
  - `[0..1]` `uint16_t emittedCount`
  - `[2..]` repeated `emittedCount` entries of `{ uint16_t slotId, uint8_t rawVal[slotSize] }`

### `0x33`: `PROT_OP_SLOT_WRITE_BATCH`
Write values to an arbitrary list of VM slots in one frame.
- **Request (`2 + ...` bytes):**
  - `[0..1]` `uint16_t count`
  - `[2..]` repeated `count` entries of `{ uint16_t slotId, uint8_t rawVal[slotSize] }`
- **Response (`2` bytes):**
  - `[0..1]` `uint16_t appliedCount`

### `0x40`: `PROT_OP_RTC_GET`
Read PLC hardware RTC time as signed 64-bit Unix seconds.
- **Request:** Empty (`0` bytes).
- **Response (`8` bytes):**
  - `[0..7]` `int64_t unixSec`

### `0x41`: `PROT_OP_RTC_SET`
Set PLC hardware RTC time.
- **Request (`8` bytes):**
  - `[0..7]` `int64_t unixSec` (UTC, years `2000..2099`; other values return `PROT_STATUS_ERR_PARAM`)
- **Response:** Empty (`0` bytes).

### `0x50`: `PROT_OP_ONEWIRE_SCAN`
Scan a 1-Wire bus on the given DIO pin for DS18B20/1-Wire ROM IDs (up to 8 sensors).
- **Request (`0` or `1` byte):**
  - `[0]` (optional) `uint8_t dioPin` (defaults to `13`)
- **Response (`1 + 8 * count` bytes):**
  - `[0]` `uint8_t count` (`0..8`)
  - `[1..]` `count` consecutive 8-byte ROM addresses
- The scan drives the pin, so it is refused with `PROT_STATUS_ERR_BUSY` when the loaded program uses the pin for anything other than a DS18B20 bus (input, output, PWM, encoder, other bus). A free pin is returned to the state it was in before the scan.

### `0x51`: `PROT_OP_UNIT_CONFIG_GET`
Read the unit configuration.
- **Request:** Empty (`0` bytes).
- **Response (`84` bytes):** the layout below. The password is never returned (bytes `38..47` are `0`).

| Offset | Size | Field |
| --- | --- | --- |
| `0` | 16 | `char[16]` unit name, null-terminated (at most `15` bytes). Default `duinos`. |
| `16` | 1 | `uint8_t stationId` (`1..247`; `0` and `248..255` are stored as `1`) |
| `17` | 1 | `uint8_t ipMode`: `0` = DHCP, `1` = static (default) |
| `18` | 4 | static IPv4 address (default `192.168.1.77`) |
| `22` | 4 | subnet mask (default `255.255.255.0`) |
| `26` | 4 | gateway (default `192.168.1.1`) |
| `30` | 2 | `uint16_t tcpPort` (default `5020`; `0` in a SET keeps the current port) |
| `32` | 1 | `uint8_t runOutputPin`: DO index lit while running, `0xFF` = none |
| `33` | 1 | `uint8_t faultOutputPin`, `0xFF` = none |
| `34` | 1 | `uint8_t estopOutputPin`, `0xFF` = none |
| `35` | 1 | `uint8_t bootMode`: `0` = run the stored program at power-up, `1` = stay stopped |
| `36` | 1 | `uint8_t safeOutputsOnStop` (`0`/`1`) |
| `37` | 1 | `uint8_t watchdogEnabled` (`0`/`1`) |
| `38` | 10 | SET only: new password, UTF-8, null-padded, at most `10` bytes (`PROT_UNIT_PASSWORD_BYTES`). First byte `0` = keep the current password. |
| `48` | 1 | `uint8_t rs485Mode`: `0` = MaraProt, `1` = Modbus RTU master, `2` = Modbus RTU slave |
| `49` | 1 | `uint8_t rs485BaudIndex`: `0..7` = `9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600` (invalid = `4`) |
| `50` | 1 | `uint8_t ntpEnabled` (`0`/`1`, default `0`) |
| `51` | 32 | `char[32]` NTP server host name or IPv4, null-terminated (default `pool.ntp.org`) |
| `83` | 1 | flags. SET: bit `0` (`0x01`) = clear the admin password (USB CDC only; returns `PROT_STATUS_ERR_STATE` on TCP/RS-485/HTTP). GET: bit `1` (`0x02`) = the unit runs in Ethernet mode (else USB). |

### `0x52`: `PROT_OP_UNIT_CONFIG_SET`
Save and apply the unit configuration.
- **Request (`48`, `50` or `84` bytes):** the `0x51` layout. A `48`-byte request leaves the RS-485 settings, NTP settings and flags unchanged; a `50`-byte request leaves the NTP settings and flags unchanged.
- **Response (`1` byte):** `[0]` `1`, sent before the settings take effect.
- RS-485 baud changes are applied once this response has left the UART. Network changes are applied about `150` ms after the response (only when IP mode, IP, mask, gateway, TCP port or unit name changed; saving non-network fields or unchanged settings does not restart DHCP or drop TCP connections).
- **Password:** the unit's admin password is up to `32` bytes (`PROT_MAX_PASSWORD_BYTES`). In this legacy frame, bytes `38..47` hold up to `10` bytes (`PROT_UNIT_PASSWORD_BYTES`); when `byte[38] != 0`, the full password is set to those `1..10` bytes (overwriting any longer password previously set via `0x5A`). Use `0x5A` (`PROT_OP_UNIT_CONFIG_EXT_SET`) to set an `11..32`-byte password. Clearing the password via byte `83` bit `0` is allowed only over `PROT_TRANSPORT_USB_CDC` (`PROT_STATUS_ERR_STATE` elsewhere).
- When the password is set, changed or cleared, every other transport's session is logged out. The session that sent the request stays logged in with its current session key.

### `0x53`: `PROT_OP_MODBUS_MAP_GET`
Read the Modbus RTU slave map (up to `64` entries).
- **Request:** Empty (`0` bytes).
- **Response (`1 + 8 * count` bytes):**
  - `[0]` `uint8_t count`
  - `[1..]` `count` entries of `8` bytes:
    - `[0]` `uint8_t table`: `0` = coil, `1` = discrete input, `2` = holding register, `3` = input register
    - `[1]` `uint8_t targetKind`: `0` DI, `1` DO, `2` AI, `3` AO, `4` VM bool, `5` VM int, `6` VM float
    - `[2..3]` `uint16_t modbusAddr`
    - `[4..5]` `uint16_t targetIdx`
    - `[6]` `uint8_t flags`: bit `0` = read-only (Modbus writes are refused)
    - `[7]` reserved

### `0x54`: `PROT_OP_MODBUS_MAP_SET`
Replace and save the Modbus RTU slave map.
- **Request (`1 + 8 * count` bytes):** the `0x53` layout, `count` `0..64`.
- **Response (`1` byte):** `[0]` `1`. `PROT_STATUS_ERR_PARAM` for a bad count or length, `PROT_STATUS_ERR_STORAGE` if the EEPROM write failed.

### `0x55`: `PROT_OP_MQTT_CONFIG_GET`
Read the MQTT publisher settings and its live status. The broker password is never returned.
- **Request:** Empty (`0` bytes).
- **Response (`172` bytes):**
  - `[0]` `uint8_t enabled`
  - `[1]` `uint8_t trigger`: `0` = interval, `1` = on change, `2` = both
  - `[2..3]` `uint16_t brokerPort` (default `1883`)
  - `[4..7]` `uint32_t intervalMs` (`100 .. 86400000`, default `5000`)
  - `[8..9]` `uint16_t keepAliveSec` (default `60`, `0` = off)
  - `[10..11]` `uint16_t minGapMs`: minimum time between two on-change publishes of one row (default `200`)
  - `[12]` `uint8_t flags`: `0x01` = a broker password is stored
  - `[13]` `uint8_t state`: `0` disabled, `1` no network (or USB mode), `2` resolving DNS, `3` connecting, `4` connected, `5` backoff after a failure
  - `[14]` `int8_t lastError`: `0`, MQTT CONNACK refusal `1..5` (`4` = bad username/password, `5` = not authorised), or an lwIP `err_t` (negative)
  - `[15]` reserved
  - `[16..19]` `uint32_t publishCount` since boot
  - `[20..67]` `char[48]` broker host name or IPv4
  - `[68..91]` `char[24]` client ID (empty = `<unitName>-<last 3 MAC bytes in hex>`)
  - `[92..123]` `char[32]` username (empty = no authentication)
  - `[124..171]` `char[48]` base topic (default `plc`)

### `0x56`: `PROT_OP_MQTT_CONFIG_SET`
Save and apply the MQTT publisher settings. The publisher reconnects if anything changed.
- **Request (`204` bytes):** the `0x55` layout for bytes `0..171` (bytes `13..19` are ignored), then:
  - `[12]` `uint8_t flags`: `0x02` = keep the stored password and ignore bytes `172..203`
  - `[172..203]` `char[32]` password
- **Response (`1` byte):** `[0]` `1`. Status `PROT_STATUS_ERR_STORAGE` if the EEPROM write failed.

### `0x57`: `PROT_OP_MQTT_MAP_GET`
Read the MQTT publish map (up to `32` rows), at most `15` rows per frame.
- **Request (`0` or `1` byte):** `[0]` (optional) `uint8_t offset` of the first row
- **Response (`3 + 32 * n` bytes):**
  - `[0]` `uint8_t total`, `[1]` `uint8_t offset`, `[2]` `uint8_t n`
  - `[3..]` `n` rows of `32` bytes each:
    - `[0]` `uint8_t targetKind` (same kinds as the Modbus map: `0` DI, `1` DO, `2` AI, `3` AO, `4` VM bool, `5` VM int, `6` VM float)
    - `[1]` `uint8_t flags`: `0x01` = retain
    - `[2..3]` `uint16_t targetIdx`
    - `[4..7]` `float32 deadband`: an on-change publish needs `|value − last published| ≥ deadband`; `0` = any change. Ignored for booleans.
    - `[8]` `uint8_t decimals` (VM float only, `0..6`)
    - `[9..31]` `char[23]` topic name. The topic is `<baseTopic>/<unitName>/<name>`. When the name is empty, it is `<kind><idx>`, e.g. `di3`, `f12`.

### `0x58`: `PROT_OP_MQTT_MAP_SET`
Replace the MQTT publish map, sending pages in order from offset `0`. The last page (`offset + n == total`) applies the map and saves it to EEPROM. Send `total = 0, n = 0` to clear it.
- **Request (`3 + 32 * n` bytes):** `[0]` `uint8_t total` (`0..32`), `[1]` `uint8_t offset`, `[2]` `uint8_t n` (`0..15`), then `n` rows in the `0x57` layout
- **Response (`1` byte):** `[0]` `1` once the map is committed, `0` while more pages are expected. Status `PROT_STATUS_ERR_PARAM` for an out-of-order page or an invalid target (the upload must restart at offset `0`), `PROT_STATUS_ERR_STORAGE` if the map was applied but not saved.

#### MQTT publishing behaviour
- MQTT 3.1.1 over plain TCP, QoS 0, Ethernet mode only.
- `<baseTopic>/<unitName>/status` is retained `online` after each connect. The Last Will (QoS 1, retained) and a clean shutdown set it to `offline`.
- Values are plain text: booleans `0`/`1`, integers in decimal, floats with the row's `decimals`.
- Failed connections retry with backoff from 2 s up to 60 s. Every row is republished after a reconnect or a map change.
- These opcodes are not served by the Web HMI (HTTP) transport.

### `0x59`: `PROT_OP_UNIT_CONFIG_EXT_GET`
Read the extended unit configuration (time zone, DST, DNS, password/PIN presence). Login required on every transport; **not** allowed over HTTP (`403`).
- **Request:** Empty (`0` bytes).
- **Response (`64` bytes, little-endian):** the layout below. Neither the admin password (`10..41`) nor the operator PIN (`42..57`) is ever returned (those bytes are `0`).

| Offset | Size | Field |
| --- | --- | --- |
| `0` | 1 | `uint8_t layoutVersion` (`1`) |
| `1` | 1 | `uint8_t dstRule`: `0` = none (default), `1` = EU (last Sunday of March `01:00` UTC to last Sunday of October `01:00` UTC) |
| `2` | 2 | `int16_t utcOffsetMin`: standard time offset from UTC in minutes (`-720..+840`, default `0`) |
| `4` | 4 | `uint8_t[4] dnsServer`: IPv4 address (`0.0.0.0` = automatic: DHCP-supplied servers in DHCP mode; gateway then `1.1.1.1` in static mode) |
| `8` | 1 | `flags`. GET: bit `0` (`0x01`) = admin password is set, bit `1` (`0x02`) = operator PIN is set. SET: bit `0` (`0x01`) = change admin password, bit `1` (`0x02`) = change operator PIN, bit `2` (`0x04`) = apply time zone fields (`dstRule`, `utcOffsetMin`), bit `3` (`0x08`) = apply `dnsServer`. |
| `9` | 1 | reserved (`0`) |
| `10` | 32 | SET only: new admin password, UTF-8, NUL-padded, up to `32` bytes (`PROT_MAX_PASSWORD_BYTES`). GET returns zeros. |
| `42` | 16 | SET only: new operator PIN, NUL-padded, up to `16` bytes (`PROT_MAX_PIN_BYTES`). GET returns zeros. |
| `58` | 6 | reserved (`0`) |

### `0x5A`: `PROT_OP_UNIT_CONFIG_EXT_SET`
Save and apply the extended unit configuration. Login required on every transport; **not** allowed over HTTP (`403`).
- **Request (`64` bytes):** the `0x59` layout (`layoutVersion` must be `1`). Only fields whose bit in `flags` (`byte[8]`) is set are validated and applied.
- **Response (`1` byte):** `[0]` `1`. `PROT_STATUS_ERR_PARAM` for a short frame, unknown `layoutVersion`, `dstRule > 1` or `utcOffsetMin` outside `-720..+840`; `PROT_STATUS_ERR_STORAGE` if the EEPROM write fails.
- **Clearing the admin password:** sending `flags` bit `0` set with an empty admin password (`byte[10] == 0`) clears the admin password and is allowed **only** over `PROT_TRANSPORT_USB_CDC` (`PROT_STATUS_ERR_STATE` on TCP or RS-485). Clearing the operator PIN (`flags` bit `1` with `byte[42] == 0`) is allowed on any non-HTTP transport.
- Changing or clearing the admin password logs out every other transport's session while the caller stays logged in.
- Changing `dnsServer` updates lwIP's resolver immediately without restarting DHCP or dropping active TCP connections.
- Time zone (`utcOffsetMin` and `dstRule`) is used by `VM_OP_WEEKLY_SCHED`; the hardware RTC and `RTC_GET`/`RTC_SET` remain UTC.

### `0xF3`: `PROT_OP_FW_ENTER_ROM_DFU`
Send ACK and jump into the STM32F407 internal ROM USB DFU bootloader (`0x1FFF0000`). Accepted only over USB CDC: the ROM bootloader offers only USB DFU and has no timeout, so over TCP, RS-485 or HTTP the request is refused with `PROT_STATUS_ERR_OPCODE`.
- **Request (`4` bytes):**
  - `[0..3]` `uint32_t magic` (`0xDF00B007`, `PROT_DFU_MAGIC`)
- **Response (`1` byte, sent prior to reset/jump):**
  - `[0]` `uint8_t accepted` (`1`)

---

## 5. Login and Encryption

### Login
- With a password set (default `admin`), every opcode except `PING`, `GET_INFO`, `AUTH_CHALLENGE` and `AUTH_VERIFY` returns `PROT_STATUS_ERR_AUTH` until the session has logged in.
- Login: send `AUTH_CHALLENGE`, then `AUTH_VERIFY` with `proof = SHA-256(sessionKey || challenge)`, where `sessionKey = SHA-256(password || challenge)` and the password is its UTF-8 bytes without a terminator.
- Each challenge allows one `AUTH_VERIFY`, successful or not. A new attempt needs a new challenge.
- After `5` failed attempts on a transport, `AUTH_VERIFY` returns `PROT_STATUS_ERR_BUSY` for `1` s. A new TCP connection does not reset the count.
- `AUTH_CHALLENGE` and a failed `AUTH_VERIFY` do not end a session that is already logged in. A successful `AUTH_VERIFY` replaces its session key.
- A session ends as described in section 3 (Sessions), and when the password is set, changed or cleared from another transport.
- With no password set, login is not needed and `AUTH_VERIFY` always succeeds. No session key is derived, so hosts send plaintext.

### Authenticated Framing v2 (`PROT_FLAG_MAC`, `0x08`)
Recommended for all clients when `GET_INFO` advertises `PROT_CAP_MAC_FRAMING` (`0x00000001`). See [docs/maraprot-v2-client.md](docs/maraprot-v2-client.md) for full byte layouts and fixed test vectors.
- **Negotiation:** After `AUTH_CHALLENGE`, send `AUTH_VERIFY` with `33` bytes (`proof[32] || 0x01`). The PLC activates v2 and replies `[0x01, 0x01]` (`2` bytes). Legacy `32`-byte `AUTH_VERIFY` requests receive `[0x01]` (`1` byte) and stay on legacy framing.
- **Key derivation:** From `K = sessionKey = SHA-256(password || challenge)`:
  - `macKey = HMAC-SHA256(K, "MaraProt mac v2")` (15 ASCII bytes, no NUL)
  - `encKey = HMAC-SHA256(K, "MaraProt enc v2")` (15 ASCII bytes, no NUL)
- **Wire format:** `verFlags = 0x10 | 0x08` (`0x18` for request; plus `0x01` / `0x02` for responses/errors). Wire payload (`payloadLen = 20 + N`, max `520`, so plaintext `N <= 500` and `<= maxMtuBytes - 20`) is:
  `ctr (uint32 LE) || ciphertext (N bytes) || tag (16 bytes)`. CRC-16 covers the whole frame as usual.
- **Counters & direction:** `dir = 0x01` for requests, `0x02` for responses. Client `ctr` starts at `1` after login and must strictly increase on every v2 request (`ctr <= lastCtr` is rejected with `ERR_AUTH`, no state change). Responses echo the request's `ctr`. Once `ctr = 0xFFFFFFFF` is reached, the session is logged out after sending that reply and the client must log in again.
- **Keystream & MAC:** Keystream block `i = 0, 1, ...` is `HMAC-SHA256(encKey, dir || ctr(4 LE) || i(2 LE))`, XORed with plaintext. `tag` is the first `16` bytes of `HMAC-SHA256(macKey, dir || header[0..9] || ctr(4 LE) || ciphertext)`.
- **Enforcement:** Once v2 is active on a session, every frame except `PING`, `GET_INFO`, and `AUTH_CHALLENGE` must be valid v2; plaintext protected opcodes, legacy `0x04` frames, bad tags, or stale counters get a plaintext `ERR_AUTH` reply with no session state change.

### Legacy Encryption (`PROT_FLAG_ENCRYPTED`, `0x04`)
- Accepted only on legacy sessions (where v2 was not negotiated). After a successful login the host may set `PROT_FLAG_ENCRYPTED` on requests; the PLC then encrypts the response payload too and sets the flag. Plaintext requests are still accepted on legacy sessions.
- An encrypted request without a logged-in session (or on an active v2 session) returns `PROT_STATUS_ERR_AUTH`.
- Only the payload is encrypted; the header and CRC are not, and the CRC covers the encrypted bytes as sent.
- Keystream: for block `b = 0, 1, ...` of `32` bytes, `SHA-256(sessionKey || seqLo || seqHi || dir || b)`, XORed with the payload. `dir` is `0x01` for requests and `0x02` for responses; `seqLo, seqHi` is the frame's `seqId`.
- **Sequence wrap protection:** To prevent keystream reuse when the 16-bit `seqId` wraps, a legacy encrypted session rejects any encrypted frame whose `seqId <= lastEncryptedSeqId` with `PROT_STATUS_ERR_AUTH` and logs out the session, requiring a fresh login (`AUTH_CHALLENGE` + `AUTH_VERIFY`) to derive a new `sessionKey`.
- Legacy XOR encryption has no message authentication; new clients should use authenticated framing v2.

---

## 6. HTTP Transport (Web HMI)

In Ethernet mode the Web HMI server serves:
- `GET /` (or `/index.html`): Web HMI from flash sector 7 (or built-in fallback page).
- `GET /api/nonce`: returns `200 OK` (`application/json`) `{"nonce":"<32 hex chars>"}` — `16` random bytes, single-use, valid for `30` s, at most `8` outstanding (oldest evicted when full).
- `POST /api/mara`: executes one MaraProt frame (`application/octet-stream`); response body is the response frame. The body length must equal `12 + payloadLen`, and encrypted frames (`PROT_FLAG_ENCRYPTED`) are rejected (`400 Bad Request`). There is no MaraProt session/login on HTTP (`GET_INFO` reports `transportKind = 1` TCP/IP; frames with `PROT_FLAG_RESPONSE` return `400`).
- `POST /api/hmi`: replaces the Web HMI stored in flash sector 7 (requires `X-Admin-Auth` and `X-Body-Sha256`).

All `POST` requests must carry a `Host` header matching this unit (IPv4 address, hostname, `hostname.local`, or NetBIOS name, with optional port); otherwise the server responds `403 Forbidden` to prevent DNS rebinding.

### Opcode Whitelist (`POST /api/mara`)
| Access level | Opcodes | Required credential |
| --- | --- | --- |
| Open | `PING` (`0x01`), `GET_INFO` (`0x02`), `VM_STATUS` (`0x10`), `WATCH_SUBSCRIBE` (`0x30`), `WATCH_POLL` (`0x31`), `SLOT_READ_BATCH` (`0x32`), `RTC_GET` (`0x40`) | None |
| Operator | `SLOT_WRITE_BATCH` (`0x33`) | `X-Hmi-Pin` (or `X-Admin-Auth`) |
| Admin | `VM_CONTROL` (`0x11`), `RTC_SET` (`0x41`), `UNIT_CONFIG_SET` (`0x52`), `MODBUS_MAP_SET` (`0x54`) | `X-Admin-Auth` |
| Denied (`403`) | All other opcodes (`UNIT_CONFIG_GET`, `UNIT_CONFIG_EXT_GET` `0x59`, `UNIT_CONFIG_EXT_SET` `0x5A`, `MODBUS_MAP_GET`, `MQTT_*`, `ONEWIRE_SCAN`, `VM_UPLOAD_*`, `AUTH_*`, `FW_ENTER_ROM_DFU` `0xF3`) | Never allowed over HTTP |

### Operator PIN (`X-Hmi-Pin`)
- Plain-text operator PIN (`UNIT_CONFIG_EXT_SET` bytes `42..57`). While no operator PIN is set, the admin password is accepted in `X-Hmi-Pin` so existing Web HMIs keep writing slots.
- `X-Hmi-Pin` never grants admin rights (`VM_CONTROL`, `RTC_SET`, `UNIT_CONFIG_SET`, `MODBUS_MAP_SET`, `POST /api/hmi`), even when it carries the admin password. Legacy Maraview HMI deploy (`POST /api/hmi` using `X-Hmi-Pin`) is no longer accepted and must use `X-Admin-Auth`.
- Missing or wrong `X-Hmi-Pin` returns `401 Unauthorized`. `5` consecutive failures from one client IP lock out that IP for `10` s.

### Admin Authentication (`X-Admin-Auth`)
Admin operations (`VM_CONTROL`, `RTC_SET`, `UNIT_CONFIG_SET`, `MODBUS_MAP_SET` on `POST /api/mara`, and `POST /api/hmi`) require a fresh nonce from `GET /api/nonce` and header:
```
X-Admin-Auth: <nonce_hex_32>:<mac_hex_64>
```
where:
```
key = SHA-256(adminPassword_utf8 || nonce_bytes_16)
msg = METHOD || " " || PATH || "\n" || SHA-256(body)
mac = HMAC-SHA256(key, msg)
```
- `adminPassword_utf8`: UTF-8 bytes of the admin password without a trailing NUL (`0` bytes if empty).
- `nonce_bytes_16`: raw `16`-byte nonce decoded from `<nonce_hex_32>`.
- `METHOD || " " || PATH || "\n"`: ASCII uppercase method (`"POST"`), space (`0x20`), request path without query (`"/api/mara"` or `"/api/hmi"`), LF (`0x0A`).
- `SHA-256(body)`: raw `32`-byte SHA-256 digest of the exact HTTP request body.
- Missing `X-Admin-Auth` returns `401 Unauthorized`. Malformed header, unknown/expired/reused nonce, or wrong MAC returns `403 Forbidden`. Wrong MACs share the `5`-failure / `10`-s per-IP lockout.

### Body Digest Header (`X-Body-Sha256`) and `POST /api/hmi` Order of Checks
Because `POST /api/hmi` streams up to `128` KB directly into flash sector 7 without buffering the whole body in RAM, the client must declare the body digest up front:
```
X-Body-Sha256: <sha256_hex_64>
```
- `<sha256_hex_64>` is `64` hex characters (lowercase preferred; uppercase accepted) encoding the `32`-byte SHA-256 digest of the full request body.
- On `POST /api/mara`, `X-Body-Sha256` is optional; if present, it must parse as `64` hex characters and match the SHA-256 of the buffered body (`403 Forbidden` otherwise).
- On `POST /api/hmi`, `X-Body-Sha256` is mandatory and checks run in this order **before** erasing flash sector 7:
  1. `Host` header matches this unit (`403 Forbidden` otherwise).
  2. Both `X-Admin-Auth` and `X-Body-Sha256` are present (`401 Unauthorized` if either is missing; nothing consumed or erased).
  3. Both headers parse cleanly (`403 Forbidden` if either is malformed or truncated; nothing erased).
  4. `Content-Length` is `1 .. HMI_MAX_BYTES` (`411 Length Required` / `413 Payload Too Large`) and no upload is already in progress (`503 Busy`).
  5. Client IP is not locked out, the nonce in `X-Admin-Auth` is valid and single-use (consumed), and the MAC verifies against the **declared** `X-Body-Sha256` digest (`403 Forbidden` on failure, nothing erased; a bad MAC counts toward the `5`-failure / `10`-s lockout).
  6. Only now is flash sector 7 erased and the body streamed into flash while computing its running SHA-256.
  7. After all `Content-Length` bytes arrive, the running SHA-256 is compared against the declared `X-Body-Sha256` digest in constant time. On mismatch, the server responds `403 Forbidden` and does not finalize the HMI flash header.

#### Worked Example (`X-Admin-Auth` on `POST /api/mara`)
Suppose `adminPassword = "admin"`, `GET /api/nonce` returned `{"nonce":"00112233445566778899aabbccddeeff"}`, and the client sends `POST /api/mara` with a `12`-byte body `4d5010000100010000009f19` (a `PING` frame with `seqId = 1`):
1. `nonce_bytes_16` = `00 11 22 33 44 55 66 77 88 99 aa bb cc dd ee ff`
2. `key = SHA-256("admin" || nonce_bytes_16)` = `4dd02ca6ffe8c7686e6ebd208f3a054f354ab7818a8ffbed71313309a33c622a`
3. `SHA-256(body)` = `a9dc39e36e5d4cff4bbe837ec1a822abdc42e30587b2aa07907eec317f1dd0a1`
4. `msg` = `"POST /api/mara\n"` (`15` bytes) `||` `SHA-256(body)` (`32` bytes) = `47` bytes total
5. `mac = HMAC-SHA256(key, msg)` = `31790e496a6ad89f2171253d3bc5d619b5eb64e2586297d870260beb549a4846`
6. Header sent:
   `X-Admin-Auth: 00112233445566778899aabbccddeeff:31790e496a6ad89f2171253d3bc5d619b5eb64e2586297d870260beb549a4846`

#### Worked Example (`POST /api/hmi` with `X-Body-Sha256` and `X-Admin-Auth`)
Suppose `adminPassword = "admin"`, `GET /api/nonce` returned `{"nonce":"00112233445566778899aabbccddeeff"}`, and the client sends `POST /api/hmi` with the `28`-byte body `<html><body>OK</body></html>`:
1. `nonce_bytes_16` = `00 11 22 33 44 55 66 77 88 99 aa bb cc dd ee ff`
2. `key = SHA-256("admin" || nonce_bytes_16)` = `4dd02ca6ffe8c7686e6ebd208f3a054f354ab7818a8ffbed71313309a33c622a`
3. `SHA-256(body)` = `bea0666961750f0c09826faffde68e9047df07663c6e844fd32b8c8ace1ed9af`
4. `msg` = `"POST /api/hmi\n"` (`14` bytes) `||` `SHA-256(body)` (`32` bytes) = `46` bytes total
5. `mac = HMAC-SHA256(key, msg)` = `efc0014c238021737355327b0b0d403c1f345c9f3ff05d0461475daa1d087e98`
6. Headers sent:
   `X-Body-Sha256: bea0666961750f0c09826faffde68e9047df07663c6e844fd32b8c8ace1ed9af`
   `X-Admin-Auth: 00112233445566778899aabbccddeeff:efc0014c238021737355327b0b0d403c1f345c9f3ff05d0461475daa1d087e98`
