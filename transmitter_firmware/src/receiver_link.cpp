#include "receiver_link.h"

ReceiverLink::ReceiverLink() : linkSerial(2) {
    // Constructor stub
}

void ReceiverLink::init() {
    // TODO: linkSerial.begin(RX_NODE_UART_BAUD, SERIAL_8N1, PIN_RX_NODE_UART_RX, PIN_RX_NODE_UART_TX)
}

bool ReceiverLink::verifyChecksum(const uint8_t* buffer, uint16_t len, uint8_t expected) {
    // TODO: Verify incoming payload checksum
    return true;
}

uint8_t ReceiverLink::computeChecksum(const uint8_t* buffer, uint16_t len) {
    // TODO: Compute XOR/sum checksum for outgoing payload
    return 0;
}

bool ReceiverLink::readReceiverData(RemoteReceiverData& rxData) {
    // TODO: Check header, unpack Receiver sensors, verify checksum
    return false;
}

void ReceiverLink::sendCommandToReceiver(const TrackingTargetCommand& cmd) {
    // TODO: Pack TrackingTargetCommand with header + checksum and transmit over linkSerial
}