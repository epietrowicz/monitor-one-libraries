
#include "Particle.h"
#include "ubloxGPS.h"
#include "DebounceSwitchRK.h"
#include "tracker_config.h"
#include "mcp_can.h"

SYSTEM_MODE(SEMI_AUTOMATIC);

// GPS pin definitions for Monitor One
#define GPS_CS_PIN (GPS_CS)   // Chip select
#define GPS_PWR_PIN (GPS_PWR) // Power enable
#define GPS_RST_PIN (GPS_RST) // Reset
#define GPS_INT_PIN (GPS_INT) // Interrupt (MCU side)
#define GPS_INT_GPS_PIN (14)  // Interrupt (GPS module side)

// CAN pin definitions for Monitor One
#define CAN_CS_PIN (CAN_CS)     // CAN chip select
#define CAN_INT_PIN (CAN_INT)   // CAN interrupt
#define CAN_RST_PIN (CAN_RST)   // CAN reset
#define CAN_PWR_PIN (CAN_PWR)   // CAN power enable
#define CAN_STBY_PIN (CAN_STBY) // CAN standby

#define USER_BUTTON_PIN (MONITORONE_USER_BUTTON) // D2

ubloxGPS *gps = nullptr;
MCP_CAN *can = nullptr;

SerialLogHandler logHandler(115200, LOG_LEVEL_TRACE, {
                                                         {"app.gps.nmea", LOG_LEVEL_INFO},
                                                         {"app.gps.ubx", LOG_LEVEL_INFO},
                                                     });

// GPS data structure
struct GPSData
{
    double latitude = 0.0;
    double longitude = 0.0;
    double altitude = 0.0;
    double speed = 0.0;
    double heading = 0.0;
    bool locked = false;
    bool stable = false;
    uint8_t satellites = 0;
    double hdop = 0.0;
    double vdop = 0.0;
    double horizontalAccuracy = 0.0;
    double verticalAccuracy = 0.0;
    time_t utcTime = 0;
};

GPSData gpsData;

void buttonHandler(DebounceSwitchState *switchState, void *context)
{
    int tapCount;
    switch (switchState->getPressState())
    {
    case DebouncePressState::SHORT:
        Log.info("Button: Short press detected");
        break;

    case DebouncePressState::LONG:
        Log.info("Button: Long press detected");
        break;

    case DebouncePressState::VERY_LONG:
        Log.info("Button: Very long press detected");
        break;

    case DebouncePressState::TAP:
        tapCount = switchState->getTapCount();
        Log.info("Button: %d taps detected", tapCount);
        break;

    default:
        break;
    }
}

// GPS power control function
bool gpsPowerControl(bool enable)
{
    digitalWrite(GPS_PWR_PIN, enable ? HIGH : LOW);
    return true;
}

// GPS SPI select function
bool gpsSpiSelect(bool select)
{
    digitalWrite(GPS_CS_PIN, select ? LOW : HIGH);
    return true;
}

void canPowerControl(bool enable)
{
    digitalWrite(CAN_PWR_PIN, enable ? HIGH : LOW);
}

void initCAN()
{
    // Power on CAN transceiver
    canPowerControl(true);
    delay(100);

    // Reset CAN controller
    digitalWrite(CAN_RST_PIN, LOW);
    delay(50);
    digitalWrite(CAN_RST_PIN, HIGH);
    delay(50);

    // Take CAN out of standby
    digitalWrite(CAN_STBY_PIN, HIGH);
    delay(10);

    // Create CAN instance
    can = new MCP_CAN(CAN_CS_PIN, SPI1);
    if (!can)
    {
        Log.error("Failed to create CAN instance");
    }

    // Initialize CAN controller
    if (can->begin(MCP_RX_ANY, CAN_500KBPS, MCP_20MHZ) != CAN_OK)
    {
        Log.error("CAN begin failed");
    }

    // Set to normal mode
    if (can->setMode(MCP_MODE_NORMAL) != MCP2515_OK)
    {
        Log.error("CAN setMode failed");
    }
}

void updateGPSData()
{
    if (!gps)
        return;

    // Lock the GPS for thread-safe access
    gps->lock();

    // Get basic GPS status
    gpsData.locked = gps->getLock();
    gpsData.stable = gps->isLockStable();
    gpsData.satellites = gps->getSatellites();
    gpsData.hdop = gps->getHDOP();
    gpsData.vdop = gps->getVDOP();
    gpsData.horizontalAccuracy = gps->getHorizontalAccuracy();
    gpsData.verticalAccuracy = gps->getVerticalAccuracy();
    gpsData.utcTime = (time_t)gps->getUTCTime();

    // Get position data if locked
    if (gpsData.locked)
    {
        gpsData.latitude = gps->getLatitude();
        gpsData.longitude = gps->getLongitude();
        gpsData.altitude = gps->getAltitude();
        gpsData.speed = gps->getSpeed(GPS_SPEED_UNIT_MPS);
        gpsData.heading = gps->getHeading();
    }

    gps->unlock();
}

void printGPSData()
{
    Log.info("=== GPS Status ===");
    Log.info("Locked: %s", gpsData.locked ? "YES" : "NO");
    Log.info("Stable: %s", gpsData.stable ? "YES" : "NO");
    Log.info("Satellites: %d", gpsData.satellites);
    Log.info("HDOP: %.2f", gpsData.hdop);
    Log.info("VDOP: %.2f", gpsData.vdop);
    Log.info("Horizontal Accuracy: %.2f m", gpsData.horizontalAccuracy);
    Log.info("Vertical Accuracy: %.2f m", gpsData.verticalAccuracy);

    if (gpsData.locked)
    {
        Log.info("Latitude: %.6f", gpsData.latitude);
        Log.info("Longitude: %.6f", gpsData.longitude);
        Log.info("Altitude: %.2f m", gpsData.altitude);
        Log.info("Speed: %.2f m/s", gpsData.speed);
        Log.info("Heading: %.2f°", gpsData.heading);
        Log.info("UTC Time: %s", Time.format(gpsData.utcTime, TIME_FORMAT_ISO8601_FULL).c_str());
    }
    else
    {
        Log.info("Waiting for GPS lock...");
    }
    Log.info("==================");
}

void setup()
{
    // Initialize GPS pins
    pinMode(GPS_CS_PIN, OUTPUT);
    pinMode(GPS_PWR_PIN, OUTPUT);
    pinMode(GPS_RST_PIN, OUTPUT);
    pinMode(GPS_INT_PIN, INPUT);

    // Set initial pin states
    digitalWrite(GPS_CS_PIN, HIGH); // CS high (deselected)
    digitalWrite(GPS_PWR_PIN, LOW); // Power off initially
    digitalWrite(GPS_RST_PIN, LOW); // Reset low

    // Initialize button
    pinMode(USER_BUTTON_PIN, INPUT_PULLUP);

    // Setup button debouncing
    DebounceSwitch::getInstance()->setup();
    DebounceSwitch::getInstance()->addSwitch(USER_BUTTON_PIN,
                                             DebounceSwitchStyle::PRESS_LOW_PULLUP,
                                             buttonHandler,
                                             nullptr);

    // Create GPS instance
    gps = new ubloxGPS(SPI1,
                       gpsSpiSelect,
                       gpsPowerControl,
                       GPS_INT_PIN,
                       GPS_INT_GPS_PIN);

    if (!gps)
    {
        Log.error("Failed to create GPS instance");
        return;
    }

    // Power on GPS
    int result = gps->on();
    if (result != SYSTEM_ERROR_NONE)
    {
        Log.error("Failed to power on GPS: %d", result);
    }
    else
    {
        Log.info("GPS powered on successfully");
    }

    // Initialize CAN
    initCAN();
}

void loop()
{
    if (gps && gps->isOn())
    {
        // Update GPS data
        updateGPSData();

        // Print GPS data every 5 seconds
        static unsigned long lastPrint = 0;
        if (millis() - lastPrint >= 5000)
        {
            printGPSData();
            lastPrint = millis();
        }
    }

    delay(100);
}