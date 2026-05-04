#include <Adafruit_BNO08x.h>
#include <Arduino.h>
#define BNO08X_RESET -1

// Webserver librairies
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>  //Try also <ESPAsyncWebSrv.h> if it doesn't work


AsyncWebServer server(80);

// Encoders library
#include <ESP32Encoder.h>  // https://github.com/madhephaestus/ESP32Encoder.git

//Encoders
ESP32Encoder encoder1;
ESP32Encoder encoder2;

//---CONSTANTS---
//Rayon roues
const int R = 3;               //[cm]
const float rayon = 20.3 / 2;  //[cm] =  wheelbase/2

const float pi = 3.14159265;

//Rapport de réduction du gearhead
const int Rapport = 157;

//Pin du contrôle moteur
const int M1A = 27;
const int M1B = 33;
const int M2A = 15;
const int M2B = 32;

// PWM SETTINGS
const int freq = 1000;
const int res = 8;
const int MA_chan = 0;   //first channel of writing
const int MB_chan = 1;   //second channel of writing
const int MA_chan2 = 2;  //third channel of writing
const int MB_chan2 = 3;  //fourth channel of writing


// PID field
const char* P_input = "KP";
const char* I_input = "KI";
const char* D_input = "KD";
const char* PB_input = "PB";
const char* KPpos_input = "KPp";
const char* KDpos_input = "KDp";
const char* KPyaw_input = "KPy";
const char* cntr_input = "CN";

// Speed
const int max_v = 255;

// Replace with your network credentials
// Check that the device used is also connected to the same wifi
const char* ssid = "YOUR_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";


// Web modifiable params
float K_P = 35;
float K_I = 1.6;
float K_D = 10;
float pitch_bias = 0;
float Kp_P = 0.08;
float Kp_D = 0.07;
float Ky_P = 12;
int cntr = 5;  // Counter to make PD_feedback and Yaw_feedback slower than PID_feedback

// PID values (text)
String P_val = String(K_P);
String I_val = String(K_I);
String D_val = String(K_D);
String PitchBias_val = String(pitch_bias);
String Kp_P_val = String(Kp_P);
String Kp_D_val = String(Kp_D);
String Ky_P_val = String(Ky_P);
String CN_val = String(cntr);

// Tracking of error
float pitch_err = 0;
float pre_error = 0;
float sum_error = 0;

float pos_ref = 0;
float pitch = 0.0;
float pitch_ref = 0.0;
float previous_pos_ref = 0;

float yaw_ref = 0;

// Declaring variables that used to be declared in PID/PD to make faster

float K_prop;
float K_int;
float K_diff;
float Kp_prop;
float Kp_diff;
float Ky_prop;

// Declaring variables that used to be declared in void loop to make faster

// To get the postion of each whell
float rad1;
float rad2;
float pos_1;
float pos_2;

int x_cmmd;
int avail_turn;  //command left available to turn

int turn_cmmd;
int yaw_cmmd;

int command;
int l;  //for the left wheel
int r;  //for the right wheel

float pos;
float pos_err;

float yaw;

// Boolean used to reset all the quantities giving informations
//on the segway relative position
bool reset = false;

// First counter to straighten the Segway
bool tooFast = false;
int tooFastCounter = 0;
int slowedCounter = 0;

// Second counter to straighten the Segway (faster)
bool tooFast2 = false;
int tooFastCounter2 = 0;
int slowedCounter2 = 0;

// Counters
int counterugh = 0;
int tempCount = 0;

// Server route for fetching the yaw value
server.on("/getYaw", HTTP_GET, [](AsyncWebServerRequest* request) {
  request->send(200, "text/plain", String(ypr.yaw));
});


// HTML root page
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE HTML><html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>PID web tuning</title>
  <style>
    .container {
      display: flex;
      justify-content: center;
      align-items: center;
      height: 10vh;
    }
    .button {
      font-size: 24px;
      padding: 16px;
      margin: 8px;
    }
  </style>
</head>
<body>
  <h2>PID web tuning</h2>
  
  <p><span id="textPropVal">Proportional gain (current: %PP%) </span>
  <input type="number" id="KP" value="%PP%" min="0" max="100" step="1">
  <button onclick="implement_P()">Submit</button></p>
  
  <p><span id="textIntVal">Integral gain (current: %II%) </span>
  <input type="number" id="KI" value="%II%" min="0" max="10" step="0.1">
  <button onclick="implement_I()">Submit</button></p>
  
  <p><span id="textDerVal">Derivative gain (current: %DD%) </span>
  <input type="number" id="KD" value="%DD%" min="0" max="100" step="1">
  <button onclick="implement_D()">Submit</button></p>
  
  <p><span id="textPitchBiasVal">Pitch Bias (current: %BB%) </span>
  <input type="number" id="PB" value="%BB%" min="-45" max="45" step="0.1">
  <button onclick="implement_B()">Submit</button></p>

  <p><span id="textKPpVal">Pos. Proportional gain (current: %KPp%) </span>
  <input type="number" id="KPp" value="%KPp%" min="0" max="100" step="0.01">
  <button onclick="implement_KpP()">Submit</button></p>

  <p><span id="textKDpVal">Pos. Derivative gain (current: %KDp%) </span>
  <input type="number" id="KDp" value="%KDp%" min="0" max="100" step="0.01">
  <button onclick="implement_KpD()">Submit</button></p>

  <p><span id="textKPyVal">Yaw Proportional gain (current: %KPy%) </span>
  <input type="number" id="KPy" value="%KPy%" min="0" max="100" step="0.1">
  <button onclick="implement_KyP()">Submit</button></p>

  <p><span id="textCNVal">Pos. PD controller counter (current: %CN%) </span>
  <input type="number" id="CN" value="%CN%" min="0" max="100" step="1">
  <button onclick="implement_CN()">Submit</button></p>

 <p>Current Yaw: <span id="currentYaw">0</span> degrees</p> 


  <div class="container">
    <button class="button" onclick="sendcmmd('W')">Forward</button>
  </div>

  <div class="container">
    <button class="button" onclick="sendcmmd('A')">Left</button>
    <button class="button" onclick="sendcmmd('X')">Stop</button>
    <button class="button" onclick="sendcmmd('D')">Right</button>
  </div>

  <div class="container">
    <button class="button" onclick="sendcmmd('S')">Backward</button>
  </div>


<script>
// Existing functions...

function updateYaw(yawValue) {
 document.getElementById('currentYaw').innerHTML = yawValue;
}

setInterval(function() {
  var xhr = new XMLHttpRequest();
  xhr.onreadystatechange = function() {
    if (xhr.readyState == 4 && xhr.status == 200) {
      updateYaw(xhr.responseText);
    }
  };
  xhr.open('GET', '/getYaw', true);
  xhr.send();
}, 1000);  // Update every second

</script>
</body>
</html>
)rawliteral";


function implement_P()
{
  var P_val = document.getElementById("KP").value;
  document.getElementById("textPropVal").innerHTML = "Proportional gain (current: " + P_val + ") ";
  console.log(P_val);
  var xhr = new XMLHttpRequest();
  xhr.open("GET", "/proportional?KP="+P_val, true);
  xhr.send();
}

function implement_I()
{
  var I_val = document.getElementById("KI").value;
  document.getElementById("textIntVal").innerHTML = "Integral gain (current: " + I_val + ") ";
  console.log(I_val);
  var xhr = new XMLHttpRequest();
  xhr.open("GET", "/integral?KI="+I_val, true);
  xhr.send();
}

function implement_D()
{
  var D_val = document.getElementById("KD").value;
  document.getElementById("textDerVal").innerHTML = "Derivative gain (current: " + D_val + ") ";
  console.log(D_val);
  var xhr = new XMLHttpRequest();
  xhr.open("GET", "/derivative?KD="+D_val, true);
  xhr.send();
}

function implement_B()
{
  var PitchBias_val = document.getElementById("PB").value;
  document.getElementById("textPitchBiasVal").innerHTML = "Pitch Bias (current: " + PitchBias_val + ") ";
  console.log(PitchBias_val);
  var xhr = new XMLHttpRequest();
  xhr.open("GET", "/pitchbias?PB="+PitchBias_val, true);
  xhr.send();
}


function implement_KpP()
{
  var Kp_P_val = document.getElementById("KPp").value;
  document.getElementById("textKPpVal").innerHTML = "Pos. Proportional gain (current: " + Kp_P_val + ") ";
  console.log(Kp_P_val);
  var xhr = new XMLHttpRequest();
  xhr.open("GET", "/kppos?ET="+Kp_P_val, true);
  xhr.send();
}

function implement_KpD()
{
  var Kp_D_val = document.getElementById("KDp").value;
  document.getElementById("textKDpVal").innerHTML = "Pos. Derivative gain (current: " + Kp_D_val + ") ";
  console.log(Kp_D_val);
  var xhr = new XMLHttpRequest();
  xhr.open("GET", "/kdpos?ET="+Kp_D_val, true);
  xhr.send();
}

function implement_KyP()
{
  var Ky_P_val = document.getElementById("KPy").value;
  document.getElementById("textKPyVal").innerHTML = "Yaw Proportional gain (current: " + Ky_P_val + ") ";
  console.log(Ky_P_val);
  var xhr = new XMLHttpRequest();
  xhr.open("GET", "/kpyaw?ET="+Ky_P_val, true);
  xhr.send();
}

function implement_CN()
{
  var CN_val = document.getElementById("CN").value;
  document.getElementById("textCNVal").innerHTML = "Pos. PD controller counter (current: " + CN_val + ") ";
  console.log(CN_val);
  var xhr = new XMLHttpRequest();
  xhr.open("GET", "/cntr?ET="+CN_val, true);
  xhr.send();
}

function sendcmmd(cmmd)
{
      var xhr = new XMLHttpRequest();
      xhr.open("GET", "/cmmd?cmd=" + cmmd, true);
      xhr.send();

}

</script>


// Replaces placeholder with button section in your web page
String processor(const String& var) {
  if (var == "PP") {
    return P_val;
  } else if (var == "II") {
    return I_val;
  } else if (var == "DD") {
    return D_val;
  } else if (var == "BB") {
    return PitchBias_val;
  } else if (var == "KPp") {
    return Kp_P_val;
  } else if (var == "KDp") {
    return Kp_D_val;
  } else if (var == "KPy") {
    return Ky_P_val;
  } else if (var == "CN") {
    return CN_val;
  }

  return String();
}


//Sensor
Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

struct euler_t {
  float yaw;
  float pitch;
  float roll;
} ypr;

#ifdef FAST_MODE
// Top frequency is reported to be 1000Hz (but freq is somewhat variable)
sh2_SensorId_t reportType = SH2_GYRO_INTEGRATED_RV;
long reportIntervalUs = 2000;
#else
// Top frequency is about 250Hz but this report is more accurate
sh2_SensorId_t reportType = SH2_ARVR_STABILIZED_RV;
long reportIntervalUs = 5000;
#endif
void setReports(sh2_SensorId_t reportType, long report_interval) {
  Serial.println("Setting desired reports");
  if (!bno08x.enableReport(reportType, report_interval)) {
    Serial.println("Could not enable stabilized remote vector");
  }
}


// Functions
//basic sign function, it returns 1 if x is positive, and -1 if not.
int sgn(int x) {
  if (x >= 0) {
    return 1;
  } else {
    return -1;
  }
}

void quaternionToEuler(float qr, float qi, float qj, float qk, euler_t* ypr, bool degrees = true) {

  float sqr = sq(qr);
  float sqi = sq(qi);
  float sqj = sq(qj);
  float sqk = sq(qk);

  ypr->yaw = atan2(2.0 * (qi * qj + qk * qr), (sqi - sqj - sqk + sqr));
  ypr->pitch = asin(-2.0 * (qi * qk - qj * qr) / (sqi + sqj + sqk + sqr));
  ypr->roll = atan2(2.0 * (qj * qk + qi * qr), (-sqi - sqj + sqk + sqr));

  if (degrees) {
    ypr->yaw *= RAD_TO_DEG;
    ypr->pitch *= RAD_TO_DEG;
    ypr->roll *= RAD_TO_DEG;
  }
}

void quaternionToEulerRV(sh2_RotationVectorWAcc_t* rotational_vector, euler_t* ypr, bool degrees = false) {
  quaternionToEuler(rotational_vector->real, rotational_vector->i, rotational_vector->j, rotational_vector->k, ypr, degrees);
}

void quaternionToEulerGI(sh2_GyroIntegratedRV_t* rotational_vector, euler_t* ypr, bool degrees = false) {
  quaternionToEuler(rotational_vector->real, rotational_vector->i, rotational_vector->j, rotational_vector->k, ypr, degrees);
}

//Function which compute the error on position
//and return the new pitch reference

float PD_feedback(float Kp_P, float Kp_D, float pos, float pos_ref) {
  float error_pos = pos - pos_ref;

  Kp_prop = Kp_P * error_pos;                     // Proportional part
  Kp_diff = Kp_D * (pos_ref - previous_pos_ref);  // Differential part,
                                                  //pos_ref instead of error_pos (put a - if error_pos)

  pitch_ref = Kp_prop;

  if (abs(pitch_ref) > 2.5) pitch_ref = sgn(pitch_ref) * 2.5;  //

  pitch_ref -= Kp_diff;
  previous_pos_ref = pos_ref;  //pos_ref instead of error_pos

  return (pitch_ref);
}

//Function which compute the error on the yaw
//and return the a command to turn

float Yaw_feedback(float Ky_P, float yaw, float yaw_ref) {
  float error_yaw = yaw - yaw_ref;
  Ky_prop = Ky_P * error_yaw;

  int turn_cmd = round(Ky_prop);

  return (turn_cmd);
}

//Functions which first compute the current error and calculate the PID
//It then return the cmmd bounded to -255 to 255

int PID_feedback(float pitch_err, float K_P, float K_I, float K_D) {
  float error = pitch_err;                   // Pitch bias adjustment made in void loop(), see ln 719
  if (abs(error) > 0.1) sum_error += error;  //add the current error to the previous one
  sum_error *= 0.98;                         //leaky integrator

  if (abs(sum_error) > 200) sum_error = sgn(sum_error) * 200;

  K_prop = K_P * error;                //proportional part of the controller
  K_int = K_I * sum_error;             //integral part of the controller
  K_diff = K_D * (error - pre_error);  //differential part of the controller

  pre_error = error;  //previous error update

  int feedback = round(K_prop + K_int + K_diff);  //round up the feedback to an integer

  if (abs(feedback) > max_v) feedback = sgn(feedback) * max_v;  //limit the feedback from min -255 to the max 255

  return (feedback);
}

// Function used to turn
void Travel(int x_command, int turn_command) {  // instruction to the motors with the command
  l = x_command - turn_command / 2;             //left wheel
  r = x_command + turn_command / 2;             //right wheel

  if (l >= 0 && r >= 0) {  // forwards and left, forwards more than left wheel
    ledcWrite(MA_chan, l);
    ledcWrite(MA_chan2, r);
    ledcWrite(MB_chan, 0);
    ledcWrite(MB_chan2, 0);
  } else if (l < 0 && r >= 0) {
    ledcWrite(MA_chan, 0);
    ledcWrite(MA_chan2, r);
    ledcWrite(MB_chan, -l);
    ledcWrite(MB_chan2, 0);
  } else if (l >= 0 && r < 0) {
    ledcWrite(MA_chan, l);
    ledcWrite(MA_chan2, 0);
    ledcWrite(MB_chan, 0);
    ledcWrite(MB_chan2, -r);
  } else if (l < 0 && r < 0) {
    ledcWrite(MA_chan, 0);
    ledcWrite(MA_chan2, 0);
    ledcWrite(MB_chan, -l);
    ledcWrite(MB_chan2, -r);
  }
}

void setup() {

  Serial.begin(115200);

  encoder1.attachFullQuad(A1, A2);  //full quadrature
  encoder1.setCount(0);             //set the count of the 1st encoder to 0

  encoder2.attachFullQuad(A3, A4);
  encoder2.setCount(0);  //set the count of the 2nd encoder to 0

  while (!Serial) delay(10);
  Serial.println("Adafruit BNO08x test!");
  delay(1000);

  // PWM
  ledcSetup(MA_chan, freq, res);
  ledcSetup(MB_chan, freq, res);
  ledcSetup(MA_chan2, freq, res);
  ledcSetup(MB_chan2, freq, res);

  // Motors
  ledcAttachPin(M1A, MA_chan);
  ledcAttachPin(M1B, MB_chan);
  ledcAttachPin(M2A, MA_chan2);
  ledcAttachPin(M2B, MB_chan2);

  // Set to 0
  ledcWrite(MA_chan, 0);
  ledcWrite(MB_chan, 0);
  ledcWrite(MA_chan2, 0);
  ledcWrite(MB_chan2, 0);

  /* Initialise the sensor */
  if (!bno08x.begin_I2C()) {
    Serial.println("Failed to find BNO08x chip");
    while (1) { delay(10); }
  }
  delay(1000);


  // Connect to Wi-Fi
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(1000);
    Serial.println("Connecting to WiFi..");
  }

  // Print ESP Local IP Address
  Serial.println(WiFi.localIP());
  // Route for root / web page
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send_P(200, "text/html", index_html, processor);
  });

  // Send a GET request to <ESP_IP>/proportional?KP=<inputMessage>
  server.on("/proportional", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    // GET input1 value on <ESP_IP>/proportional?KP=<inputMessage>
    if (request->hasParam(P_input)) {
      inputMessage = request->getParam(P_input)->value();
      P_val = inputMessage;
      K_P = P_val.toFloat();
    } else {
      inputMessage = "No message sent";
    }
    request->send(200, "text/plain", "OK");
  });

  server.on("/integral", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    // GET input1 value on <ESP_IP>/proportional?KP=<inputMessage>
    if (request->hasParam(I_input)) {
      inputMessage = request->getParam(I_input)->value();
      I_val = inputMessage;
      K_I = I_val.toFloat();
    } else {
      inputMessage = "No message sent";
    }
    request->send(200, "text/plain", "OK");
  });

  server.on("/derivative", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    // GET input1 value on <ESP_IP>/proportional?KP=<inputMessage>
    if (request->hasParam(D_input)) {
      inputMessage = request->getParam(D_input)->value();
      D_val = inputMessage;
      K_D = D_val.toFloat();
    } else {
      inputMessage = "No message sent";
    }
    request->send(200, "text/plain", "OK");
  });


  //________-----_____


  // Route for updating Kp_P
  server.on("/kppos", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (request->hasParam("ET")) {
      Kp_P = request->getParam("ET")->value().toFloat();
      Kp_P_val = String(Kp_P);
    }
    request->send(200);
  });

  // Route for updating Kp_D
  server.on("/kdpos", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (request->hasParam("ET")) {
      Kp_D = request->getParam("ET")->value().toFloat();
      Kp_D_val = String(Kp_D);
    }
    request->send(200);
  });

  // Route for updating Ky_P
  server.on("/kpyaw", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (request->hasParam("ET")) {
      Ky_P = request->getParam("ET")->value().toFloat();
      Ky_P_val = String(Ky_P);
    }
    request->send(200);
  });

  // Route for updating cntr
  server.on("/cntr", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (request->hasParam("ET")) {
      cntr = request->getParam("ET")->value().toInt();
      CN_val = String(cntr);
    }
    request->send(200);
  });

  //_________-------____________

  // // Send a GET request to <ESP_IP>/pitchbias?PB=<inputMessage>
  server.on("/pitchbias", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    // GET input1 value on <ESP_IP>/pitchbias?PB=<inputMessage>
    if (request->hasParam(PB_input)) {
      inputMessage = request->getParam(PB_input)->value();
      PitchBias_val = inputMessage;
      pitch_bias = PitchBias_val.toFloat();
    } else {
      inputMessage = "No message sent";
    }
    request->send(200, "text/plain", "OK");
  });

  server.on("/cmmd", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    if (request->hasParam("cmd")) {
      inputMessage = request->getParam("cmd")->value();

      if (inputMessage == "W") {
        pos_ref -= 30;  // Positon ref if now -30 cm if we press Backward
      } else if (inputMessage == "S") {
        pos_ref += 30;  // Positon ref if now +30 cm if we press Backward
      } else if (inputMessage == "X") {
        reset = true;  // Reset all quantities related to segway position to 0
                       //and stop the segway
      } else if (inputMessage == "A") {
        yaw_ref += 30;  // Rotation of 30° to the left
      } else if (inputMessage == "D") {
        yaw_ref -= 30;  // Rotation of 30° to the right
      }
    }
    request->send(200, "text/plain", "OK");
  });

  server.begin();
}

void loop() {

  //Get the position of the segway
  // Minus sign because the encoders are psotioned back to back so the rotation is opposite
  rad1 = -(encoder1.getCount() / 4) * 2 * pi / (32 * Rapport);
  rad2 = (encoder2.getCount() / 4) * 2 * pi / (32 * Rapport);

  //Position of the segway in [cm]
  pos_1 = rad1 * R;
  pos_2 = rad2 * R;


  if (bno08x.wasReset()) {
    Serial.print("sensor was reset ");
    setReports(reportType, reportIntervalUs);
  }

  if (bno08x.getSensorEvent(&sensorValue)) {
    // in this demo only one report type will be received depending on FAST_MODE define (above)
    switch (sensorValue.sensorId) {
      case SH2_ARVR_STABILIZED_RV:
        quaternionToEulerRV(&sensorValue.un.arvrStabilizedRV, &ypr, true);
        break;
      case SH2_GYRO_INTEGRATED_RV:
        // faster (more noise?)
        quaternionToEulerGI(&sensorValue.un.gyroIntegratedRV, &ypr, true);
        break;
    }
    static long last = 0;
    long now;
  }

  pitch = -ypr.pitch - pitch_bias;  // Get the pitch angle. Minus comes from the change of wiring with the motor
  // This is were we include the pitch bias.


  pos = (pos_1 + pos_2) / 2;  //Average of the position of the 2 wheels

  yaw = (pos_1 - pos_2) / (2 * rayon) * 360 / (2 * pi);  //angle [deg]

  // If condition to make the PID_feedback faster than the other loops
  if (counterugh == cntr) {

    pitch_ref = PD_feedback(Kp_P, Kp_D, pos, pos_ref);

    yaw_cmmd = -Yaw_feedback(Ky_P, yaw, yaw_ref);

    counterugh = 0;
  }
  counterugh++;

  // Reset all the quantitites related to the segway relative position in space
  //and stop the segway
  if (reset) {
    encoder1.setCount(0);
    encoder2.setCount(0);
    pos_ref = 0;
    yaw_ref = 0;
    rad1 = 0;
    rad2 = 0;
    pos_1 = 0;
    pos_2 = 0;
    pos = 0;
    yaw = 0;

    pitch_ref = PD_feedback(Kp_P, 0.001, 0, 0);
    yaw_cmmd = -Yaw_feedback(Ky_P, 0, 0);

    reset = false;
  }

  // Reduces pitch_ref if segway is going too fast and will soon not be able to keep up

  if (abs(pitch_ref) >= 0.1 && abs(x_cmmd) > 150) {
    tooFastCounter++;
    if (tooFastCounter >= 10) {
      tooFast = true;
      tooFastCounter = 0;
    }
  } else tooFastCounter = 0;

  if (tooFast == true && slowedCounter <= 20) {
    pitch_ref = 0.1 * sgn(pitch_ref);
    slowedCounter++;
  } else {
    slowedCounter = 0;
    tooFast = false;
  }

  // Second counter if the first one failed to straighten the segway
  if (abs(pitch_ref) >= 0.1 && abs(x_cmmd) > 220) {
    tooFastCounter2++;
    if (tooFastCounter2 >= 5) {
      tooFast2 = true;
      tooFastCounter2 = 0;
    }
  } else tooFastCounter2 = 0;

  if (tooFast2 == true && slowedCounter2 <= 10) {
    pitch_ref = 0 * sgn(pitch_ref);
    slowedCounter2++;
  } else {
    slowedCounter2 = 0;
    tooFast2 = false;
  }

  pos_err = pos - pos_ref;
  pitch_err = pitch - pitch_ref;

  if (abs(pitch) < 50) {  // If we are at a proper angle,

    x_cmmd = PID_feedback(pitch_err, K_P, K_I, K_D);  // Computes command to keep stable

    avail_turn = 255 - abs(x_cmmd);  // Available power to give motors to turn from 0 to 255.

    // Saturating yaw command with available motor voltage (prioritising stabilisation over turning)
    if (abs(yaw_cmmd) > avail_turn) yaw_cmmd = sgn(yaw_cmmd) * avail_turn;

    Travel(x_cmmd, yaw_cmmd);  // Function that instructs motors what to do

  } else {  // Stop motors if angle of no return is passed
    Travel(0, 0);
  }
}
