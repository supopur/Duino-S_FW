# MaraProt v2 Authenticated Framing — Client Implementation Guide

This document specifies how a MaraProt client (such as **MaraFlow** or **Maraview** in Java) negotiates, builds, verifies, and parses **authenticated framing v2** frames against the Duino-S (`F407PLC`) firmware.

All multi-byte integers are **little-endian**.

---

## 1. Capability Discovery (`GET_INFO`)

`PROT_OP_GET_INFO` (`0x02`) returns **48 bytes** (previously 44 bytes):

| Offset | Size | Field | Description |
| --- | --- | --- | --- |
| `0..43` | 44 | *(existing fields)* | `protoVersion`, `modelId`, `fwVersion`, `transportKind`, `maxMtuBytes`, `vmState`, `imagePayloadCrc32`, `projectHash`, `modelName[24]` |
| `44..47` | 4 | `capabilities` | `uint32` LE bitmask |

Capability bits:
- `0x00000001` (`PROT_CAP_MAC_FRAMING`): Authenticated framing v2 supported.
- `0x00000002` (`PROT_CAP_UNIT_CFG_EXT`): Extended unit config (`0x59`/`0x5A`) supported.
- `0x00000004` (`PROT_CAP_HTTP_ADMIN`): HTTP `GET /api/nonce` + `X-Admin-Auth` supported.

Legacy parsers that check `resp.length >= 44` continue to work unchanged. A client that checks `(capabilities & 0x00000001) != 0` (or simply sends the 33-byte `AUTH_VERIFY` and checks the response length) can negotiate v2.

---

## 2. Login and v2 Negotiation

### Step 1: `AUTH_CHALLENGE` (`0x03`)
Send an empty plaintext request (`verFlags = 0x10`, `payloadLen = 0`).

Response (`17` bytes):
- `[0]` `authRequired`: `1` if a password is set, `0` if empty.
- `[1..16]` `challenge`: 16 random bytes.

If `authRequired == 0`, no password is set and no shared secret exists; the session remains plaintext (do not activate v2).

### Step 2: Derive `sessionKey` and `proof`
Given UTF-8 `password` bytes (no NUL terminator):
```text
sessionKey = SHA-256(password || challenge)          // 32 bytes
proof      = SHA-256(sessionKey || challenge)        // 32 bytes
```

### Step 3: `AUTH_VERIFY` (`0x04`) with v2 Request
Send a **33-byte** plaintext request (`verFlags = 0x10`, `payloadLen = 33`):
- `[0..31]` `proof` (32 bytes)
- `[32]` `framingRequest = 0x01` (asks for authenticated framing v2)

Response:
- **v2 active (`2` bytes):** `[0] = 0x01`, `[1] = 0x01`.
  - Initialize client state: `v2Active = true`, `nextCtr = 1`.
  - Derive session subkeys (Step 4).
- **Legacy fallback (`1` byte):** `[0] = 0x01`.
  - Server does not support v2 (or `authRequired == 0` / `framingRequest != 1`). Keep `v2Active = false` and use legacy framing (`0x04`).
- **Errors:**
  - `0x07` (`ERR_AUTH`): wrong proof or no outstanding challenge.
  - `0x04` (`ERR_BUSY`): 5 consecutive failures triggered the 1 s lockout.

### Step 4: Derive v2 Subkeys (KDF)
Using HMAC-SHA256 with `sessionKey` (32 bytes) as the HMAC key and the exact ASCII labels (**15 bytes each, no NUL terminator**):
```text
macKey = HMAC-SHA256(sessionKey, "MaraProt mac v2")   // 32 bytes
encKey = HMAC-SHA256(sessionKey, "MaraProt enc v2")   // 32 bytes
```

Exact KDF label bytes in hex:
- `"MaraProt mac v2"`: `4d 61 72 61 50 72 6f 74 20 6d 61 63 20 76 32`
- `"MaraProt enc v2"`: `4d 61 72 61 50 72 6f 74 20 65 6e 63 20 76 32`

---

## 3. v2 Frame Wire Layout

Every v2 frame uses the standard 10-byte MaraProt header and trailing 2-byte CRC-16, with `PROT_FLAG_MAC` (`0x08`) set in `verFlags`:

```text
+--------+--------+----------+-----------+-------+--------+--------+------------+
| magic0 | magic1 | verFlags | stationId | seqId | opcode | status | payloadLen |
|  0x4D  |  0x50  |  flags   |  1 byte   | 2 LE  | 1 byte | 1 byte |    2 LE    |
+--------+--------+----------+-----------+-------+--------+--------+------------+
  0        1        2          3           4..5    6        7        8..9

+----------+------------------------+---------------+--------+
|   ctr    |       ciphertext       |      tag      | crc16  |
|   4 LE   |        N bytes         |   16 bytes    |  2 LE  |
+----------+------------------------+---------------+--------+
  10..13     14 .. (13 + N)           (14+N)..(29+N)  (30+N)..(31+N)
```

Field rules:
- `verFlags`:
  - Request: `0x10 | 0x08 = 0x18` (`PROT_VERSION_1 | PROT_FLAG_MAC`).
  - Response (OK): `0x10 | 0x01 | 0x08 = 0x19` (`PROT_VERSION_1 | PROT_FLAG_RESPONSE | PROT_FLAG_MAC`).
  - Response (Error): `0x10 | 0x01 | 0x02 | 0x08 = 0x1B`.
  - `PROT_FLAG_ENCRYPTED` (`0x04`) **must not** be set with `PROT_FLAG_MAC` (`0x08`); the PLC rejects frames with both flags set (`ERR_AUTH`).
- `payloadLen`: total wire payload length = `4 + N + 16 = 20 + N` (`20 .. 520`).
  - Even for a 0-byte command (such as `VM_STATUS`), `N = 0` and `payloadLen = 20` (total frame = `32` bytes).
- `ctr`: unsigned 32-bit little-endian counter (`1 .. 0xFFFFFFFF`).
- `ciphertext`: `N` bytes (`plaintext XOR keystream`). Empty (`0` bytes) when `N == 0`.
- `tag`: first `16` bytes of the 32-byte HMAC-SHA256 tag.
- `crc16`: CRC-16-CCITT (`poly = 0x1021`, `init = 0xFFFF`, no final XOR) over bytes `0 .. (9 + payloadLen)` as sent on the wire.

---

## 4. Building and Verifying v2 Frames

### Direction Byte (`dir`)
- `dir = 0x01` for **requests** (client -> PLC).
- `dir = 0x02` for **responses** (PLC -> client).

### Keystream Generation
For block index `i = 0, 1, ...` (`uint16` LE, 32 keystream bytes per block):
```text
msg        = dir(1) || ctr(4 LE) || i(2 LE)           // 7 bytes
keystream_i = HMAC-SHA256(encKey, msg)                // 32 bytes
```
XOR `plaintext[offset .. offset + min(32, N - offset) - 1]` with `keystream_i[0 ..]`.
For decryption on the receiver, apply the exact same XOR operation.

### MAC Tag Calculation
Compute over the **wire header bytes `0..9` as sent** and the **ciphertext** (encrypt-then-MAC):
```text
fullTag = HMAC-SHA256(macKey, dir(1) || header[0..9] || ctr(4 LE) || ciphertext[0..N-1])
tag     = fullTag[0..15]                              // first 16 bytes
```
Note that `header[8..9]` holds `payloadLen = 20 + N` (the wire payload length, **not** `N`).
Because `header[0..9]` is covered by the MAC, tampering with `verFlags`, `stationId`, `seqId`, `opcode`, `status`, or `payloadLen` is detected.

On receiving a response:
1. Verify CRC-16 over `frame[0 .. 9 + wireLen]`.
2. Match `RESPONSE` flag, `seqId`, `opcode`, and `stationId` as usual.
3. If `status != 0` and `PROT_FLAG_MAC` (`0x08`) is **not** set (e.g., plaintext `ERR_AUTH` or `ERR_CRC`), treat it as an unauthenticated error reply (do not advance/expect a v2 tag).
4. Otherwise require `PROT_FLAG_MAC` (`0x08`) to be set, `wireLen >= 20`, and response `ctr == requestCtr`.
5. Compute expected `tag` with `dir = 0x02` and compare all 16 bytes in constant time (`MessageDigest.isEqual`). **Reject if mismatched.**
6. Decrypt `ciphertext` using `dir = 0x02` and `ctr`.

---

## 5. Session Rules, Limits, and Counter Lifecycle

- **Strict counter ordering:** Start `ctr` at `1` after login and increment by `1` for every v2 request (`ctr` is unsigned 32-bit). The PLC rejects any `ctr <= lastAcceptedCtr` with plaintext `ERR_AUTH` and makes **no** state change.
- **Counter exhaustion (`0xFFFFFFFF`):** Once a request with `ctr = 0xFFFFFFFF` succeeds and receives its v2 reply, the PLC logs the session out. No further protected frames are accepted until the client performs `AUTH_CHALLENGE` + `AUTH_VERIFY` again (starting a fresh session at `ctr = 1`).
- **Allowed plaintext commands while v2 is active:** `PING` (`0x01`), `GET_INFO` (`0x02`), and `AUTH_CHALLENGE` (`0x03`) remain accepted in plaintext (and receive plaintext replies); they may also be sent wrapped in v2. All other opcodes (including `AUTH_VERIFY` while logged in) and legacy `0x04` frames receive a plaintext `ERR_AUTH` reply without disrupting the active v2 session.
- **Plaintext size limit under v2:**
  ```text
  maxPlaintext = min(maxMtuBytes, 520) - 20
  ```
  - With default `maxMtuBytes = 512`: `maxPlaintext = 492` bytes (`UPLOAD_BEGIN` returns `maxChunk = 488`).
  - With `maxMtuBytes = 520`: `maxPlaintext = 500` bytes (`UPLOAD_BEGIN` returns `maxChunk = 496`).
  - `WATCH_SUBSCRIBE`: chunk slot lists so `3 + 2 * count <= maxPlaintext` (at most `244` slots per frame at `512` MTU, or `248` at `520` MTU).
  - `WATCH_POLL` and `SLOT_READ_BATCH`: server caps responses to `maxPlaintext` automatically.
  - `MODBUS_MAP_GET`: single-frame response is `1 + 8 * count` bytes (at most `61` entries at `512` MTU / `62` at `520` MTU under v2).
- **Legacy sessions:** Legacy `0x04` sessions remain supported for backwards compatibility, but the PLC now refuses encrypted legacy frames whose 16-bit `seqId` wraps or repeats (`seqId <= lastEncryptedSeqId`) with `ERR_AUTH` and logs out the session so a new `sessionKey` must be negotiated.

---

## 6. Reference Java Implementation Snippet

```java
private static final byte[] LABEL_MAC_V2 = "MaraProt mac v2".getBytes(StandardCharsets.US_ASCII);
private static final byte[] LABEL_ENC_V2 = "MaraProt enc v2".getBytes(StandardCharsets.US_ASCII);

private static byte[] hmacSha256(byte[] key, byte[]... parts) throws IOException {
    try {
        javax.crypto.Mac mac = javax.crypto.Mac.getInstance("HmacSHA256");
        mac.init(new javax.crypto.spec.SecretKeySpec(key, "HmacSHA256"));
        for (byte[] part : parts) {
            if (part != null && part.length > 0) mac.update(part);
        }
        return mac.doFinal();
    } catch (java.security.GeneralSecurityException e) {
        throw new IOException("HmacSHA256 unavailable", e);
    }
}

private static void cryptV2(byte[] encKey, int dir, long ctr, byte[] data) throws IOException {
    byte[] msg = new byte[7];
    msg[0] = (byte) (dir & 0xFF);
    msg[1] = (byte) (ctr & 0xFF);
    msg[2] = (byte) ((ctr >>> 8) & 0xFF);
    msg[3] = (byte) ((ctr >>> 16) & 0xFF);
    msg[4] = (byte) ((ctr >>> 24) & 0xFF);
    int off = 0, blk = 0;
    while (off < data.length) {
        msg[5] = (byte) (blk & 0xFF);
        msg[6] = (byte) ((blk >>> 8) & 0xFF);
        blk++;
        byte[] ks = hmacSha256(encKey, msg);
        for (int i = 0; i < 32 && off < data.length; i++, off++) {
            data[off] ^= ks[i];
        }
    }
}

private static byte[] computeTagV2(byte[] macKey, int dir, byte[] hdr10, byte[] ctr4, byte[] cipher)
        throws IOException {
    byte[] full = hmacSha256(macKey, new byte[]{(byte) dir}, hdr10, ctr4, cipher);
    return java.util.Arrays.copyOf(full, 16);
}
```

---

## 7. Fixed Test Vectors

These vectors are verified against the firmware C implementation (`tests/host/test_mara_prot_v2.c`) and Python `hashlib`/`hmac`.

### Vector 1: Key Derivation & Login Proof
Inputs:
- `password`: `"testpass"` (`74 65 73 74 70 61 73 73`)
- `challenge` (`16` bytes): `00 01 02 03 04 05 06 07 08 09 0a 0b 0c 0d 0e 0f`

Outputs:
- `sessionKey` (`32` bytes):
  `1f56a75c91009b16111eb91ca00be4768798d7855155883e634915a585723441`
- `proof` (`32` bytes):
  `aef5e987bf1c74a9bb85609287278c163003436781bee937a282828efeb84371`
- `macKey` (`32` bytes):
  `fdaafe9d0c422c17cfbf763df6de6c267a0ff3a747f962688ff1959228306445`
- `encKey` (`32` bytes):
  `8e3497237738d9ada3bd859fe7fa19f1f279eaa49b443f35fa388359ce49c4eb`

### Vector 2: Single-Block Request & Response (`VM_CONTROL`, `START`)
Inputs:
- `stationId = 0x01`, `seqId = 0x002A` (`42`), `opcode = 0x11` (`VM_CONTROL`), `ctr = 1`
- Request plaintext (`1` byte): `01` (`PROT_CTRL_START`)

Request intermediates & wire frame (`33` bytes):
- Header (`10` bytes): `4d 50 18 01 2a 00 11 00 15 00` (`payloadLen = 21`)
- `ctr` (`4` bytes LE): `01 00 00 00`
- Keystream block `i = 0` (`dir = 0x01`, `ctr = 1`):
  `4a3294b40a04bd75503958531f69d7855bc126abd9d28e66b594da05c650837e`
- Ciphertext (`1` byte): `4b` (`0x01 ^ 0x4a`)
- Tag (`16` bytes): `e0bf50bc4a8ef1aa9770c60f27c57bee`
- CRC-16 (`2` bytes LE): `09 c2` (`0xC209`)
- **Full request frame (`33` bytes):**
  `4d5018012a0011001500010000004be0bf50bc4a8ef1aa9770c60f27c57bee09c2`

Response intermediates & wire frame (`34` bytes, `runState = 1`, `estopActive = 0`):
- Header (`10` bytes): `4d 50 19 01 2a 00 11 00 16 00` (`payloadLen = 22`, `status = 0`)
- Response plaintext (`2` bytes): `01 00`
- Keystream block `i = 0` (`dir = 0x02`, `ctr = 1`):
  `6c05f4797c011c924e4e3c27323650e3024a60d3f344053585cfdb5560d19b77`
- Ciphertext (`2` bytes): `6d 05`
- Tag (`16` bytes): `33cacc9fdbf46b7fa1ec2c2dff9271bb`
- CRC-16 (`2` bytes LE): `17 5d` (`0x5D17`)
- **Full response frame (`34` bytes):**
  `4d5019012a0011001600010000006d0533cacc9fdbf46b7fa1ec2c2dff9271bb175d`

### Vector 3: Multi-Block Request & Response (`SLOT_WRITE_BATCH`, 38-byte plaintext)
Exercises crossing the 32-byte keystream block boundary (`i = 0` and `i = 1`).

Inputs:
- `stationId = 0x01`, `seqId = 0x002B` (`43`), `opcode = 0x33` (`SLOT_WRITE_BATCH`), `ctr = 2`
- Request plaintext (`38` bytes): `count = 6`, slots `0..5` with `uint32` values `0x11223344 .. 0x11223349`:
  `0600000044332211010045332211020046332211030047332211040048332211050049332211`

Request intermediates & wire frame (`70` bytes):
- Keystream block `i = 0` (`dir = 0x01`, `ctr = 2`):
  `1135930e686835b84457cd82a122800e9be9ff65be2fb1d8e4ab2d70c25b1617`
- Keystream block `i = 1` (`dir = 0x01`, `ctr = 2`):
  `8fe2597721ea178ce7b79b05c62148555693a336155a67e581487a50c3c6598d`
- **Full request frame (`70` bytes):**
  `4d5018012b0033003a00020000001735930e2c5b17a9455788b18333820edddadd74bd2ff6ebc6ba29708a6834068ae2104403fb8c381cce94c6ab11f310fb09f9ec4b850500`

Response (`34` bytes, plaintext `appliedCount = 6` -> `06 00`):
- **Full response frame (`34` bytes):**
  `4d5019012b0033001600020000003cefded6ac2255325978ce936e1017c509a001f2`
