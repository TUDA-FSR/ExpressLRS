#define MAVLINK_COMM_NUM_BUFFERS 1
#include <CRSFHandset.h>

// Takes a MAVLink message wrapped in CRSF and possibly converts it to a CRSF telemetry message
void convert_mavlink_to_crsf_telem(crsf_addr_e destination, uint8_t *CRSFinBuffer, uint8_t count);

bool isThisAMavPacket(uint8_t *buffer, uint16_t bufferSize);
uint16_t buildMAVLinkELRSModeChange(uint8_t mode, uint8_t *buffer);

// RADIO_STATUS of the TX module for a ground station on USB or the backpack, in the convention of the MAVLink
// handset: rssi/remrssi are the downlink/uplink LQ scaled to 0-254, noise/remnoise the downlink/uplink SNR in dB
// (signed, as uint8), txbuf the free space of the buffer for data to the vehicle in percent.
uint16_t buildMAVLinkRadioStatus(uint8_t downlinkLq, uint8_t uplinkLq, int8_t downlinkSnr, int8_t uplinkSnr,
                                 uint8_t txbufFree, uint8_t *buffer);