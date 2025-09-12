#include <math.h>

#include <WiFi.h>
#include <PubSubClient.h>

#include "secrets.h"

constexpr int PIN_THERMISTOR           = 1;       // GPIO1 = ADC1_CH0 (ADC2 does not work while Wi-Fi is on)
constexpr int ADC_SAMPLES              = 16;      // readings averaged per measurement
constexpr float SUPPLY_MV              = 3300.0f; // divider supply voltage
constexpr float ADC_MAX_MV             = 3100.0f; // approx. upper limit of the ADC at default attenuation
constexpr float R_SERIES_KOHM          = 10.0f;   // fixed resistor between 3.3 V and the ADC pin
constexpr float R_NOMINAL_KOHM         = 10.0f;   // thermistor resistance at T_NOMINAL_K
constexpr float T_NOMINAL_K            = 298.15f; // 25 °C
constexpr float B_COEFF                = 3950.0f; // thermistor B coefficient
constexpr float KELVIN_OFFSET          = 273.15f;
constexpr uint32_t PUBLISH_INTERVAL_MS = 1000;
constexpr uint32_t MQTT_RETRY_MS       = 2000;
constexpr uint32_t WIFI_TIMEOUT_MS     = 20000;

static WiFiClient wifi_client;
static PubSubClient mqtt_client(wifi_client);

static uint32_t last_publish_ms    = 0;
static uint32_t last_mqtt_retry_ms = 0;

// connects to Wi-Fi. restarts the board if it does not connect within WIFI_TIMEOUT_MS
static void connectWiFi()
{
	Serial.printf("Connecting to Wi-Fi: %s\n", WIFI_SSID);
	WiFi.mode(WIFI_STA);
	WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

	uint32_t start_ms = millis();
	while (WiFi.status() != WL_CONNECTED)
	{
		if (millis() - start_ms > WIFI_TIMEOUT_MS)
		{
			Serial.println("\nWi-Fi timeout, restarting");
			ESP.restart();
		}
		delay(500);
		Serial.print(".");
	}

	Serial.printf("\nConnected, IP address: %s\n", WiFi.localIP().toString().c_str());
}

// tries once to connect to the MQTT broker. returns true on success
static bool connectMqtt()
{
	char client_id[32];
	snprintf(client_id, sizeof(client_id), "esp32-temp-%s", WiFi.macAddress().c_str());

	Serial.print("Connecting to MQTT... ");
	if (mqtt_client.connect(client_id, MQTT_USERNAME, MQTT_PASSWORD))
	{
		Serial.println("connected");
		return true;
	}

	Serial.printf("failed, rc=%d, retrying in %u ms\n", mqtt_client.state(), (unsigned)MQTT_RETRY_MS);
	return false;
}

// reads the thermistor pin ADC_SAMPLES times and returns the average voltage in millivolts
static float readMillivolts()
{
	uint32_t sum_mv = 0;
	for (int i = 0; i < ADC_SAMPLES; i++) { sum_mv += analogReadMilliVolts(PIN_THERMISTOR); }
	return (float)sum_mv / ADC_SAMPLES;
}

// converts the divider voltage to C with the B-parameter equation
// returns NAN if the voltage is outside the range the ADC can measure
static float millivoltsToCelsius(float mv)
{
	if (mv <= 0.0f || mv >= ADC_MAX_MV) { return NAN; }

	float r_kohm = R_SERIES_KOHM * mv / (SUPPLY_MV - mv);
	float temp_k = 1.0f / (1.0f / T_NOMINAL_K + logf(r_kohm / R_NOMINAL_KOHM) / B_COEFF);
	return temp_k - KELVIN_OFFSET;
}

// measures the temperature and publishes it to MQTT_TOPIC
static void publishTemperature()
{
	float mv     = readMillivolts();
	float temp_c = millivoltsToCelsius(mv);

	if (isnan(temp_c))
	{
		Serial.printf("ADC: %.0f mV | out of range, not published\n", mv);
		return;
	}

	char payload[16];
	snprintf(payload, sizeof(payload), "%.2f", temp_c);
	bool ok = mqtt_client.publish(MQTT_TOPIC, payload);

	Serial.printf("ADC: %.0f mV | Temp: %s C | publish to %s: %s\n", mv, payload, MQTT_TOPIC, ok ? "OK" : "FAILED");
}

// starts the serial port and Wi-Fi and sets up the MQTT client
void setup()
{
	Serial.begin(115200);
	delay(1000);
	Serial.println("\nBooting ESP32...");

	analogReadResolution(12);

	connectWiFi();
	mqtt_client.setServer(MQTT_BROKER, MQTT_PORT);
}

// keeps the connections alive and publishes a measurement every PUBLISH_INTERVAL_MS
void loop()
{
	if (WiFi.status() != WL_CONNECTED)
	{
		Serial.println("Wi-Fi lost, reconnecting...");
		connectWiFi();
	}

	uint32_t now_ms = millis();

	if (!mqtt_client.connected())
	{
		if (now_ms - last_mqtt_retry_ms >= MQTT_RETRY_MS)
		{
			last_mqtt_retry_ms = now_ms;
			connectMqtt();
		}
		return;
	}

	mqtt_client.loop();

	if (now_ms - last_publish_ms >= PUBLISH_INTERVAL_MS)
	{
		last_publish_ms = now_ms;
		publishTemperature();
	}
}
