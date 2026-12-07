#include "telemetry_control.h"
#include <math.h>

TelemetryControl::TelemetryControl()
    : receiverIp(255, 255, 255, 255),
      hasReceiverIp(false),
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

void TelemetryControl::setTxData(const ControlPacket &data)
{
    if (txMutex != nullptr && xSemaphoreTake(txMutex, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        txData = data;
        xSemaphoreGive(txMutex);
    }
}

void TelemetryControl::updateTelemetry()
{

    int pktSize = 0;
    while ((pktSize = telemUdp.parsePacket()) > 0)
    {
        if (pktSize == sizeof(TelemetryPacket))
        {
            TelemetryPacket incoming{};
            telemUdp.read((uint8_t *)&incoming, sizeof(TelemetryPacket));

            if (isfinite(incoming.pitchDeg))
            {
                if (rxMutex != nullptr && xSemaphoreTake(rxMutex, pdMS_TO_TICKS(5)) == pdTRUE)
                {
                    rxData = incoming;
                    xSemaphoreGive(rxMutex);
                }
                receiverIp = telemUdp.remoteIP();
                hasReceiverIp = true;
                lastRxMs = millis();
            }
        }
        else
        {
            telemUdp.flush();
        }
    }

    if (millis() - lastTxMs >= 50)
    {
        lastTxMs = millis();
        ControlPacket snapshot{};
        if (txMutex != nullptr && xSemaphoreTake(txMutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            snapshot = txData;
            xSemaphoreGive(txMutex);
        }

        IPAddress targetIp = hasReceiverIp ? receiverIp : IPAddress(255, 255, 255, 255);
        telemUdp.beginPacket(targetIp, UDP_TELEM_PORT);
        telemUdp.write((uint8_t *)&snapshot, sizeof(ControlPacket));
        telemUdp.endPacket();
    }
}

bool TelemetryControl::isConnected(uint32_t timeoutMs) const
{
    return hasReceiverIp && ((millis() - lastRxMs) <= timeoutMs);
}

TelemetryPacket TelemetryControl::getRxData() const
{
    TelemetryPacket copy{};
    if (rxMutex != nullptr && xSemaphoreTake(rxMutex, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        copy = rxData;
        xSemaphoreGive(rxMutex);
    }
    return copy;
}