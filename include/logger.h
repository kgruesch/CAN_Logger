#ifndef _LOGGER_H
#define _LOGGER_H

struct Logging{
    bool    logger  {false},
            garbage  {false},
            data  {false};
    int     ID {0},
            ID_all {false};
////////
    bool    did_log {false};        // True when 0x999 is active (enables DME DID polling & comparison logging)
    bool    did_header {false};     // Tracks whether the 0x999 CSV/column header has been printed
////////
};

////////
// Special 3-nibble hex serial input command that activates DME DID polling & logging
// against CANdata.boost and CANdata.IAT. Not a real CAN arbitration ID.
#define DID_LOG_ID 0x999
////////

int handleSerialCommands();

#endif  