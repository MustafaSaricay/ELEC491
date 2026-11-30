# CarLink protocol (v1)

JSON text frames over a WebSocket: `ws://<pi-address>:8770/`. The Pi is the server, the phone the client.
Only one phone controls the car at a time.

Conventions: `throttle` and `steer` are in [-1, 1]. `throttle` + = forward, `steer` + = **left**.
Poses are vehicle-centre `[x_m, y_m, yaw_deg]` in the testbed frame.

## Handshake

1. Phone → `{"type":"hello","v":1,"token":"<token>","device":"Pixel 8"}`. Must be the first frame, within 3 s.
2. Pi → `{"type":"welcome","v":1,"manual_allowed":true,"heartbeat_timeout_s":0.5,"drive_timeout_s":0.3}`, then a `status`.

The Pi refuses a connection by closing it with one of these codes (the app does not retry them):

| Code | Meaning |
|---|---|
| 4001 | first frame was not a valid `hello` |
| 4003 | wrong token (answered after 1 s to slow down guessing) |
| 4009 | another phone is in control and still sending |
| 4010 | this phone was silent for `takeover_after_s` (2 s) and another one took over |

## Phone → Pi

| Message | When | Effect |
|---|---|---|
| `{"type":"hb","seq":12,"t":123456}` | every 100 ms | Heartbeat. The Pi answers `hb_ack`. With no heartbeat for `heartbeat_timeout_s` (0.5 s), any motion stops and `fault` is set. |
| `{"type":"drive","throttle":0.5,"steer":-0.2}` | 20 Hz while a manual control is held, then one zero frame | Manual driving (development). IDLE → MANUAL. With no drive frame for `drive_timeout_s` (0.3 s), throttle goes to 0 and the state goes back to IDLE. Ignored during PARKING/SUMMONING/ESTOP, and when `allow_manual = false`. The Pi scales throttle by `manual_max_throttle`. |
| `{"type":"cmd","cmd":"park"}` | button | Start parking in the bay. |
| `{"type":"cmd","cmd":"summon"}` or `{..., "target":[x,y,yaw_deg]}` | button | Drive to `target`. If `target` is missing, go back to the pose where the last park started. |
| `{"type":"cmd","cmd":"stop"}` | button | Cancel the task or manual drive, stop. Not latched. |
| `{"type":"cmd","cmd":"estop"}` | button | Stop and **latch**: nothing moves until `reset`. |
| `{"type":"cmd","cmd":"reset"}` | button | Release the e-stop latch. |

## Pi → Phone

| Message | When |
|---|---|
| `{"type":"hb_ack","seq":12,"t":123456}` | reply to each `hb`; `t` echoed back so the phone can measure round-trip time |
| `{"type":"status","state":"MANUAL","fault":null,"throttle":0.2,"steer":-0.2,"manual_allowed":true,"autonomy_available":false,"control_ok":true,"pose":null,"battery_v":null}` | 10 Hz and after every `cmd`. `throttle`/`steer` are the values the motor process **actually applied**. `fault` is the reason for the last automatic stop and is cleared by the next command. `pose` and `battery_v` stay null until localization and battery monitoring exist. |
| `{"type":"event","level":"info"\|"warn"\|"error","msg":"..."}` | something the user should see (rejected command, failsafe stop, task finished) |

States: `IDLE`, `MANUAL`, `PARKING`, `SUMMONING`, `ESTOP`.

## Safety layers (outermost first)

1. **App**: hold-to-drive buttons release when the finger lifts or slides off, or when the app goes to the background.
2. **Pi server**: heartbeat timeout (0.5 s), drive timeout (0.3 s), stop on disconnect, latched e-stop.
3. **Motor-control process**: stops the motor if the server's setpoint is older than `cmd_timeout_s` (0.25 s) or the server process is gone. Throttle increases are slew-limited; decreases are instant.
4. **Server, if the motor process dies**: writes PWM duty 0 itself and latches ESTOP.

Wi-Fi e-stop is not a real emergency stop: a physical cut-off switch on the car is still needed (proposal fallback).
