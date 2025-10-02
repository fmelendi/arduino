#include <Controllino.h>
#include <SPI.h>
#include <Ethernet.h>
#include <ArduinoHttpClient.h>
#include <ArduinoRS485.h>
#include <ModbusTCPClient.h>

// ================== DEDUG VARIABLES ==================

int DB = 0;         //DeBug variable
int LED_CHECK = A0;
unsigned long BLINK_REF_TIME  = 0;
int BLINK_CHECK_LED = 500;
bool LED_CHECK_STATE = HIGH;

// ================== CONFIGURATION ==================
unsigned long SENDDATA_REF_TIME = 0;
int SENDDATA_TIME_INT = 20000;

byte MAC[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
IPAddress IP_CONTROLLINO(192,168,0,116);

// Server InfluxDB
const char* IP_SERVER_INFLUXDB = "192.168.0.26";
int PORT = 8086;
const char* DATABASE_NAME = "setup_monitoring";

// ================== GAS FLOWMETERS ==================
IPAddress IP_FLOWMETER_INPUT(192,168,0,120);
IPAddress IP_FLOWMETER_OUTPUT(192,168,0,121);

// Ethernet
EthernetClient ETH_CLIENT_MODBUS; //ethClient_modbus;
ModbusTCPClient modbusTCPClient(ETH_CLIENT_MODBUS);

// ================== COOLING FLOWMETER ==================
int COOLING_FLOWMETER_PIN = 19;
float CALIBRATION_FACTOR = 7.5;

volatile unsigned int pulseCount = 0;
float flowRate = 0.0;
unsigned long refTime = 0;

// ================== INTERLOCK ==================

int MAINFRAME_INTERLOCK_PIN = CONTROLLINO_R0;
float GAS_FLOW_TH = 55.0;
float COOLING_FLOW_TH = 2.0;

// Interrupt Service Routine (ISR)
void pulseCounter() {
  pulseCount++;
}

void setup() {
  // put your setup code here, to run once:
  pinMode(MAINFRAME_INTERLOCK_PIN, OUTPUT);
  digitalWrite(MAINFRAME_INTERLOCK_PIN, LOW);
  pinMode(LED_CHECK,OUTPUT);
  Serial.begin(9600);
  if(DB == 1){
    while (!Serial) {}
  }      // Check the Serial connection
  
  delay(1000);
  Serial.println(F("Avvio sistema..."));
  Ethernet.begin(MAC, IP_CONTROLLINO);

  Serial.print(F("IP Controllino: "));
  Serial.println(Ethernet.localIP());

  pinMode(COOLING_FLOWMETER_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(COOLING_FLOWMETER_PIN), pulseCounter, RISING);

  Serial.println(F("Setup completato"));
  refTime = BLINK_REF_TIME = SENDDATA_REF_TIME = millis();
}

void loop() {
  // put your main code here, to run repeatedly:
  if((millis()-BLINK_REF_TIME)>=BLINK_CHECK_LED){
    LED_CHECK_STATE = !LED_CHECK_STATE;
    digitalWrite(LED_CHECK, LED_CHECK_STATE);
    BLINK_REF_TIME = millis();
  }


  float gas_flow_in   = read_gas_flow(IP_FLOWMETER_INPUT);
  float gas_flow_out  = read_gas_flow(IP_FLOWMETER_OUTPUT);
  float cooling_flow  = read_cooling_flow(5000);
//  char buf_gas_in[16], buf_gas_out[16], buf_cool_flow[16];
/*
  // Convert float to String
  dtostrf(gas_flow_in,   6, 3, buf_gas_in);   // 6 Minimum field width, 3 Number of decimal, buf_gas_in Destination String
  dtostrf(gas_flow_out,  6, 3, buf_gas_out);
  dtostrf(cooling_flow,  4, 2, buf_cool_flow);
  
  //String for the database
  snprintf(measures, sizeof(measures),
           "GAS_FLOWMETER Gas_input=%s,Gas_output=%s\n"
           "COOLING_FLOWMETER Water_output=%s\n",
           buf_gas_in, buf_gas_out, buf_cool_flow);
*/
  // Interlock machine 
  //Serial.print("interlock function result: "); Serial.println(interlock_function(gas_flow_in, cooling_flow));
  digitalWrite(MAINFRAME_INTERLOCK_PIN, interlock_function(gas_flow_in, cooling_flow));

  // Send data to database
  if((millis()-SENDDATA_REF_TIME)>= SENDDATA_TIME_INT){
    String measures_to_send = build_measure_string(gas_flow_in, gas_flow_out, cooling_flow);
    if(DB==1){
      Serial.print(measures_to_send);
    }
    Serial.print(measures_to_send);

    if(measures_to_send.length()>0){
      send_data_influxdb(measures_to_send, ETH_CLIENT_MODBUS, IP_SERVER_INFLUXDB, PORT, DATABASE_NAME);
    }
    SENDDATA_REF_TIME=millis();
  }
}

// ================== MY FUNCTIONS ==================

//void send_data_influxdb(const char* data, EthernetClient client_eth, const char* ip_server, int port, const char* database_name) {
void send_data_influxdb(String data, EthernetClient client_eth, const char* ip_server, int port, const char* database_name) {
   
  HttpClient client(client_eth, ip_server, port);
  client.setTimeout(5000); // 5s timeout

  char url[64];
  snprintf(url, sizeof(url), "/write?db=%s", database_name);
  if(DB == 1){
    Serial.println(url);
    Serial.println("Data to send: " + String(data));
  }
  client.beginRequest();
  client.post(url);
  client.sendHeader("Content-Type", "text/plain; charset=utf-8");
  client.sendHeader("Content-Length", data.length());
  client.beginBody();
  client.print(data);
  client.endRequest();

  int statusCode = client.responseStatusCode();
  //String response = client.responseBody();

  Serial.print(F("HTTP Status: ")); Serial.println(statusCode);
  if (statusCode < 0) {
    Serial.println(F("Errore HTTP, resetto Ethernet..."));
    resetEthernet();
  }
  client.stop();
}

void resetEthernet() {
  Ethernet.begin(MAC, IP_CONTROLLINO);
  delay(1000);
  Serial.println(F("Ethernet reset eseguito"));
}

float modbus_16bit_register_pair_to_float(uint16_t a, uint16_t b) {
  uint32_t combined = ((uint32_t)a << 16) | b;
  float f;
  memcpy(&f, &combined, sizeof f);
  return f;
}

float read_gas_flow(IPAddress add) {
  
  float gas_flow = NAN;

  if (modbusTCPClient.begin(add)) {
    if (modbusTCPClient.connected()) {
      if(DB == 1){
        Serial.print(F("Connecting to: ")); Serial.println(ETH_CLIENT_MODBUS.remoteIP());
      }
      if (modbusTCPClient.requestFrom(3, 0x4000, 2)) {
        int first_register = modbusTCPClient.read();
        int second_register = modbusTCPClient.read();
        gas_flow = modbus_16bit_register_pair_to_float(first_register, second_register);
      }
    }
  }
  modbusTCPClient.stop();
  return gas_flow;
}

float read_cooling_flow(int time_interval) {
  if ((millis() - refTime) > (unsigned long)time_interval) {
    noInterrupts();
    unsigned int pulses = pulseCount;
    pulseCount = 0;
    interrupts();

    float frequency = 1000.0 * ((float)pulses / time_interval);
    flowRate = frequency / CALIBRATION_FACTOR;

    refTime = millis();
  }
  return flowRate;
}

// Function to measure, control the measurements, and create the String data format
String build_measure_string(float gas_in, float gas_out, float cooling) {

  String measures = "";

  // --- GAS INPUT ---
  //float gas_in = read_gas_flow(IP_FLOWMETER_INPUT);
  if (!isnan(gas_in)) {
    char buf[16];
    dtostrf(gas_in, 6, 3, buf);
    measures += "GAS_FLOWMETER_IN value=" + String(buf) + "\n";
  } 

  // --- GAS OUTPUT ---
  //float gas_out = read_gas_flow(IP_FLOWMETER_OUTPUT);
  if (!isnan(gas_out)) {
    char buf[16];
    dtostrf(gas_out, 6, 3, buf);
    measures += "GAS_FLOWMETER_OUT value=" + String(buf) + "\n";
  } 

  // --- COOLING FLOW ---
  //float cooling = read_cooling_flow(5000);
  if (!isnan(cooling)) {
    char buf[16];
    dtostrf(cooling, 4, 2, buf);
    measures += "COOLING_FLOWMETER Water_output=" + String(buf) + "\n";
  } 
  return measures;
}

bool interlock_function(float gas_value, float cooling_value){
  if(gas_value < GAS_FLOW_TH || cooling_value < COOLING_FLOW_TH || isnan(gas_value)){
    return 0;
  } else {
  return 1;
  } 
}




