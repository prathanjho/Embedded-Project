#include "telemetry_control.h"
#include <math.h>

TelemetryControl::TelemetryControl()
    : peerPort(UDP_TELEM_PORT),
      hasPeer(false),
      lastRxMs(0),
      lastTxMs(0),
      txMutex(nullptr),
      rxMutex(nullptr)
{
}

bool TelemetryControl::begin()
{
    if (txMutex == nullptr)
        txMutex = xSemaphoreCreateMutex();
    if (rxMutex == nullptr)
        rxMutex = xSemaphoreCreateMutex();

    if (txMutex == nullptr || rxMutex == nullptr)
        return false;

    return telemUdp.begin(UDP_TELEM_PORT) == 1;
}

void TelemetryControl::updateTelemetry()
{
    int pktSize = 0;
    while ((pktSize = telemUdp.parsePacket()) > 0)
    {
        if (pktSize == sizeof(ControlPacket))
        {
            ControlPacket incoming{};
            telemUdp.read((uint8_t *)&incoming, sizeof(ControlPacket));

            if (isfinite(incoming.distance) &&
                isfinite(incoming.pitchDeg) &&
                isfinite(incoming.rollDeg) &&
                isfinite(incoming.yawSkew) &&
                isfinite(incoming.tiltAngle) &&
                isfinite(incoming.panAngle))
            {
                if (rxMutex != nullptr && xSemaphoreTake(rxMutex, pdMS_TO_TICKS(5)) == pdTRUE)
                {
                    rxData = incoming;
                    xSemaphoreGive(rxMutex);
                }
                peerIp = telemUdp.remoteIP();
                peerPort = telemUdp.remotePort();
                hasPeer = true;
                lastRxMs = millis();
            }
        }
        else
        {
            telemUdp.flush();
        }
    }

    if (hasPeer && (millis() - lastTxMs >= 100))
    {
        lastTxMs = millis();
        TelemetryPacket snapshot{};
        if (txMutex != nullptr && xSemaphoreTake(txMutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            snapshot = txData;
            xSemaphoreGive(txMutex);
        }

        telemUdp.beginPacket(peerIp, UDP_TELEM_PORT);
        telemUdp.write((uint8_t *)&snapshot, sizeof(TelemetryPacket));
        telemUdp.endPacket();
    }
}

bool TelemetryControl::isConnected(uint32_t timeoutMs) const
{
    return hasPeer && ((millis() - lastRxMs) <= timeoutMs);
}

ControlPacket TelemetryControl::getRxData() const
{
    ControlPacket copy{};
    if (rxMutex != nullptr && xSemaphoreTake(rxMutex, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        copy = rxData;
        xSemaphoreGive(rxMutex);
    }
    return copy;
}

void TelemetryControl::setTxData(const TelemetryPacket &data)
{
    if (txMutex != nullptr && xSemaphoreTake(txMutex, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        txData = data;
        xSemaphoreGive(txMutex);
    }
}