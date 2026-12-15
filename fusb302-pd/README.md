# fusb302-pd

Allocation-free USB Power Delivery receive framing for an FUSB302B.
**DS** refers to [onsemi FUSB302B/D, Rev. 5 (August 2021)](https://www.onsemi.com/download/data-sheet/pdf/fusb302b-d.pdf).
**PD** refers to USB Power Delivery R3.2 V1.2 (August 2026).

Use `decode` for a capture, or `read_frame` with an already configured
controller and a caller-owned buffer. Both check the SOP* token, ordinary
header length, revision and CRC. Only control and data messages are
supported. Extended messages are rejected before reading the body because
their length can depend on the extended header (PD Table 6.3).

A successful CRC check is not a policy decision. This crate does not
configure automatic GoodCRC, transmit messages or negotiate power.
