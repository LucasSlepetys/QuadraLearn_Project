This directory is reserved for the normal ESP32 application (`main.cpp` in diagram
F01 and tab 03). Its entry point and build selection are not implemented yet.
The existing generated `src/main.cpp` remains unchanged for now.

The agreed application sequence is:

1. Initialize shared services with PWM off; obtain configuration and a boot ID.
2. Call `locomotion_initialize`, then prime sensor/output snapshots through
   `locomotion_update` before accepting movement requests.
3. Each cooperative pass progresses the independent sensor/output/UART services.
4. Dispatch complete requests through the public functions. Admission uses the
   last snapshots already supplied; `RequestContext.now_us` supplies current age.
5. Call `locomotion_update` once, with current time and the latest snapshots/report.
6. Pass its output instruction to ServoOutput; return the report on a later pass.
7. Transmit pending replies/status without waiting for motion completion.

The application serializes calls. Incoming messages are not movement ticks.
The future normal and bench builds must select separate entry points.
