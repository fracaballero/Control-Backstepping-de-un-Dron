#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include "salidas_banco.h"
#include "kalman_rp.h"
#include "telemetria_wifi.h"

// ==================================================
// ESP32 + MPU6050
// BACKSTEPPING MATRICIAL DE ACTITUD
// RECEPTOR + ESC FISICOS: MANUAL Y BACKSTEPPING ROLL/PITCH DE BANCO
// V6 integral: BANCO SIN HELICES. NO APTO PARA VUELO.
// Yaw-rate: calculado siempre; actuacion opcional condicionada a identificacion.
// ==================================================

#define SDA_PIN 8
#define SCL_PIN 9

constexpr float PI_F = 3.14159265358979323846f;
constexpr float D2R = PI_F / 180.0f;
constexpr float R2D = 180.0f / PI_F;

// Control nominal a 100 Hz
constexpr uint32_t CONTROL_US = 10000;

// Telemetria CSV
constexpr uint32_t GRAFICA_MS = 40; // CSV a 25 Hz, control nominal 100 Hz


// --------- PARAMETROS DEL MATLAB ---------

const float J[3] = {
  0.005f, 0.006f, 0.009f
};

const float K1[3] = {
  3.0f, 3.0f, 3.0f
};

const float K2[3] = {
  5.0f, 5.0f, 5.0f
};

// V6: integral experimental de banco, solo roll y pitch.
// Valores provisionales, no identificados ni validados para vuelo.
const float KI[3] = {1.0f, 1.0f, 0.0f}; // s^-2
constexpr float LIMITE_INTEGRAL = 0.25f; // rad*s
float integralError[3] = {0, 0, 0};
static_assert(USAR_CH5 && !HABILITAR_YAW_BANCO, "Banco integral: CH5 obligatorio y yaw sin actuacion");
static_assert(ESC_TOPE_BANCO <= 2000, "V6 integral: restaurar ESC_TOPE_BANCO=1300 para banco sin helices");

// --------- IMU ---------

uint8_t direccionMPU = 0x68;
struct Muestra { float acc[3]; float gyro[3]; };
enum class Lectura { SinDato, OK, Error, Saturada };
uint32_t erroresI2C = 0;
uint32_t ultimoPollUs = 0;
bool sensorOK = false;
bool controlOK = false;
bool imuLista = false;

// Estado de actitud Euler ZYX [rad]
float eta[3] = {0, 0, 0};

// Velocidad angular del cuerpo FRD [rad/s]
float omega[3] = {0, 0, 0}; // entrada filtrada del controlador
float omegaMedida[3] = {0, 0, 0}; // despues del DLPF fisico, antes del IIR software
constexpr float FC_GYRO_HZ = 15.0f;
bool filtroIniciado = false;
uint32_t muestrasSaturadas = 0;
uint32_t muestrasInvalidas = 0;
float filtrarGyro(float anterior, float actual, float dt) {
  const float a = 1.0f - expf(-2.0f*PI_F*FC_GYRO_HZ*dt);
  return anterior+a*(actual-anterior);
}

// Offset del giroscopio en grados/s
float gyroBias[3] = {0, 0, 0}; // calibracion estatica dps, ejes sensor
KalmanRP ekf;
// La calibracion estima el estado inicial; NO define el objetivo del control.
constexpr float TRIM_ROLL_DEG=0.0f, TRIM_PITCH_DEG=0.0f;
constexpr float MAX_INCLINACION_CAL_DEG=10.0f;
const float referenciaInicial[3]={TRIM_ROLL_DEG*D2R,TRIM_PITCH_DEG*D2R,0.0f};
// Acelerometro: rellenar tras calibracion de seis posiciones, ejes sensor FLU.
const float ACC_BIAS_G[3]={0.0f,0.0f,0.0f};
const float ACC_SCALE[3]={1.0f,1.0f,1.0f};
float gravedadInicial=1.0f;
float normaAcc=1.0f;

// Errores y momentos
float errorAng[3] = {0, 0, 0};
float z[3] = {0, 0, 0};
float tau[3] = {0, 0, 0};
float referencia[3] = {0, 0, 0};

// Sensor: +X adelante, +Y izquierda, +Z arriba.
// Estas orientaciones deben comprobarse en la
// placa IMU antes de interpretar los signos.

bool estimadorIniciado = false;
uint32_t ultimaMuestraUs = 0;
uint32_t ultimoControlUs = 0;
uint32_t ultimaGraficaMs = 0;
uint32_t ultimoDatoValidoUs = 0;

// --------- FUNCIONES AUXILIARES ---------

float envolver(float ang) {
  return atan2f(sinf(ang), cosf(ang));
}

void limpiarControl() {
  for (int i = 0; i < 3; i++) {
    errorAng[i] = 0;
    integralError[i] = 0;
    z[i] = 0;
    tau[i] = 0;
  }
}

// --------- MPU6050: I2C directo, sin libreria externa ---------
// Rango +/-8 g (4096 LSB/g), +/-1000 grados/s (32.8 LSB/dps).
// DLPF=3, frecuencia de salida 100 Hz. INT no necesita cable.
bool leerRegistros(uint8_t reg, uint8_t *datos, size_t n) {
  Wire.beginTransmission(direccionMPU);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    ++erroresI2C;
    return false;
  }
  size_t recibidos = Wire.requestFrom(direccionMPU, n, true);
  if (recibidos != n || Wire.available() < (int)n) {
    while (Wire.available()) Wire.read();
    ++erroresI2C;
    return false;
  }
  for (size_t i = 0; i < n; ++i) datos[i] = Wire.read();
  return true;
}

bool escribirRegistro(uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(direccionMPU);
  Wire.write(reg);
  Wire.write(valor);
  if (Wire.endTransmission(true) == 0) return true;
  ++erroresI2C;
  return false;
}

bool configurarRegistro(uint8_t reg, uint8_t valor) {
  uint8_t leido = 0;
  return escribirRegistro(reg, valor) &&
         leerRegistros(reg, &leido, 1) && leido == valor;
}

bool iniciarSensor() {
  Wire.end();
  if (!Wire.begin(SDA_PIN, SCL_PIN, 100000)) {
    Serial.println("# No se pudo iniciar I2C");
    return false;
  }
  Wire.setTimeOut(20); // No bloquear indefinidamente por desconexion.
  delay(100);
  bool encontrado = false;
  for (uint8_t dir = 0x68; dir <= 0x69; ++dir) {
    direccionMPU = dir;
    // Confirmar ACK con STOP antes de intentar una lectura combinada.
    // endTransmission(false) difiere la transaccion en Arduino-ESP32.
    Wire.beginTransmission(dir);
    uint8_t respuesta = Wire.endTransmission(true);
    if (respuesta != 0) {
      Serial.printf("# I2C 0x%02X: sin ACK, codigo=%u, SDA=%d SCL=%d\n",
                    dir, respuesta, digitalRead(SDA_PIN), digitalRead(SCL_PIN));
      continue;
    }
    uint8_t identidad = 0;
    if (!leerRegistros(0x75, &identidad, 1)) {
      Serial.printf("# I2C 0x%02X: ACK recibido, pero fallo leyendo WHO_AM_I\n", dir);
      continue;
    }
    Serial.printf("# Direccion 0x%02X, WHO_AM_I=0x%02X\n", dir, identidad);
    // WHO_AM_I es 0x68 incluso cuando AD0 selecciona 0x69.
    if (identidad == 0x68) { encontrado = true; break; }
    Serial.println("# Identidad distinta de MPU6050; no aplicar configuracion sin identificar el chip");
  }
  if (!encontrado) {
    Serial.printf("# MPU6050 no detectado: SDA=%d SCL=%d; revisar conexion y WHO_AM_I\n", SDA_PIN, SCL_PIN);
    return false;
  }
  if (!escribirRegistro(0x6B, 0x80)) return false; // Reset.
  delay(150);
  if (!configurarRegistro(0x6B, 0x01)) return false; // PLL X, despierto.
  delay(100);
  const uint8_t config[][2] = {
    {0x6C, 0x00}, // Todos los ejes activos.
    {0x6A, 0x00}, // FIFO y maestro auxiliar desactivados.
    {0x23, 0x00}, // Sin FIFO.
    {0x1A, 0x03}, // DLPF gyro 42 Hz, accel 44 Hz.
    {0x19, 0x09}, // 1000 / (1+9) = 100 Hz.
    {0x1B, 0x10}, // +/-1000 dps, sin self test.
    {0x1C, 0x10}, // +/-8 g, sin self test.
    {0x37, 0x00}, // Estado se limpia SOLO leyendo INT_STATUS.
    {0x38, 0x01}  // DATA_RDY, se consulta por I2C.
  };
  for (const auto &par : config) {
    if (!configurarRegistro(par[0], par[1])) {
      Serial.printf("# Error configurando registro 0x%02X\n", par[0]);
      return false;
    }
  }
  delay(200);
  Serial.println("# MPU6050 configurado: 100 Hz, +/-8 g, +/-1000 dps");
  return true;
}

int16_t entero16(const uint8_t *p) {
  uint16_t u = (uint16_t(p[0]) << 8) | p[1];
  return u < 0x8000 ? int16_t(u) : int16_t(int32_t(u) - 65536);
}

Lectura leerMuestra(Muestra &m) {
  uint8_t estado;
  // Una sola consulta DATA_RDY por intento; no repetir en el estimador.
  if (!leerRegistros(0x3A, &estado, 1)) return Lectura::Error;
  if (!(estado & 0x01)) return Lectura::SinDato;
  uint8_t b[14];
  if (!leerRegistros(0x3B, b, sizeof(b))) return Lectura::Error;
  // Rafaga coherente: accel XYZ, temperatura (omitida), gyro XYZ.
  for (int i = 0; i < 3; ++i) {
    int16_t a = entero16(b + 2*i);
    int16_t g = entero16(b + 8 + 2*i);
    if (a > 32700 || a < -32700 || g > 32700 || g < -32700)
      return Lectura::Saturada;
    m.acc[i] = (a / 4096.0f - ACC_BIAS_G[i])*ACC_SCALE[i];
    m.gyro[i] = g / 32.8f;
  }
  return Lectura::OK;
}

// Calibracion SIMPLE del sesgo gyro: ~2 s de muestras con la IMU inmovil.
// Valida dispersion y norma de gravedad antes de capturar referencia.
bool calibrarGiroscopio() {
  constexpr unsigned N=200;
  Serial.println("# CAL: inmovil y nivelado, CH5 OFF, gas minimo (2 s)");
  delay(300);
  double gsum[3]={},gsq[3]={},asum[3]={},asq[3]={},angsum[2]={},angsq[2]={};
  unsigned n=0; uint32_t inicio=millis();
  while(n<N && millis()-inicio<8000){
    Muestra m{}; Lectura r=leerMuestra(m);
    if(r==Lectura::Error){Serial.printf("# CAL ERROR I2C: muestras=%u, errores=%lu\n",n,(unsigned long)erroresI2C);return false;}
    if(r!=Lectura::OK){delay(1);continue;}
    float roll=atan2f(m.acc[1],m.acc[2]);
    float pitch=atan2f(m.acc[0],sqrtf(m.acc[1]*m.acc[1]+m.acc[2]*m.acc[2]));
    float an[2]={roll,pitch};
    for(int i=0;i<3;i++){gsum[i]+=m.gyro[i];gsq[i]+=m.gyro[i]*m.gyro[i];asum[i]+=m.acc[i];asq[i]+=m.acc[i]*m.acc[i];}
    for(int i=0;i<2;i++){angsum[i]+=an[i];angsq[i]+=an[i]*an[i];}
    ++n;delay(1);
  }
  if(n<N){Serial.printf("# CAL ERROR: muestras=%u/%u\n",n,N);return false;}
  float a[3],gv[3],maxG=0,maxA=0;
  for(int i=0;i<3;i++){
    a[i]=asum[i]/n;gv[i]=gsum[i]/n;
    maxG=fmaxf(maxG,sqrtf(fmaxf(0,gsq[i]/n-gv[i]*gv[i])));
    maxA=fmaxf(maxA,sqrtf(fmaxf(0,asq[i]/n-a[i]*a[i])));
  }
  float norm=sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);
  // Diagnostico: imprimir las mediciones ANTES de decidir si la referencia es valida.
  Serial.printf("# CAL DATOS: ax=%.4f ay=%.4f az=%.4f norma=%.4f g\n",a[0],a[1],a[2],norm);
  Serial.printf("# CAL DATOS: gx=%.4f gy=%.4f gz=%.4f dps; stdG=%.4f dps stdA=%.4f g\n",gv[0],gv[1],gv[2],maxG,maxA);
  bool calOK=true;
  if(maxG>2.0f){Serial.println("# CAL RECHAZO: stdG > 2 dps (movimiento/ruido gyro)");calOK=false;}
  if(maxA>0.05f){Serial.println("# CAL RECHAZO: stdA > 0.05 g (movimiento/ruido accel)");calOK=false;}
  // Tolerancia provisional exclusivamente para ensayo de banco sin helices.
  // No confundir la norma medida en reposo con una calibracion de escala/offset.
  if(!isfinite(norm)||norm<0.80f||norm>1.15f){Serial.println("# CAL RECHAZO: norma fuera de 0.80..1.15 g (banco)");calOK=false;}
  else if(norm<0.85f){Serial.println("# CAL AVISO: norma baja; SOLO BANCO SIN HELICES. Calibrar acelerometro en 6 posiciones antes de volar.");}
  if(a[2]<0.5f){Serial.println("# CAL RECHAZO: az < 0.5 g; comprobar orientacion fisica IMU FLU");calOK=false;}
  if(fabsf(gv[0])>10||fabsf(gv[1])>10||fabsf(gv[2])>10){Serial.println("# CAL RECHAZO: sesgo gyro > 10 dps");calOK=false;}
  float rollCal=atan2f(a[1],a[2]);
  float pitchCal=atan2f(a[0],sqrtf(a[1]*a[1]+a[2]*a[2]));
  if(!isfinite(rollCal)||!isfinite(pitchCal)||fabsf(rollCal)*R2D>MAX_INCLINACION_CAL_DEG||fabsf(pitchCal)*R2D>MAX_INCLINACION_CAL_DEG){
    Serial.println("# CAL RECHAZO: nivelar chasis y comprobar orientacion IMU");calOK=false;
  }
  if(!calOK)return false;
  for(int i=0;i<3;i++)gyroBias[i]=gv[i];
  float roll=atan2f(a[1],a[2]);
  float pitch=atan2f(a[0],sqrtf(a[1]*a[1]+a[2]*a[2]));
  float R[2];for(int i=0;i<2;i++)R[i]=fmaxf(0,angsq[i]/n-(angsum[i]/n)*(angsum[i]/n));
  ekf.reset(roll,pitch,R[0],R[1],maxG*D2R);
  gravedadInicial=norm;
  eta[0]=roll;eta[1]=pitch;eta[2]=0;
  // El objetivo de actitud queda fijo en el trim configurado, independiente del arranque.
  for(int i=0;i<3;i++){referencia[i]=referenciaInicial[i];omega[i]=omegaMedida[i]=0;}
  estimadorIniciado=true;filtroIniciado=false;
  Serial.printf("# CAL OK: ref absoluta roll=%.3f pitch=%.3f deg, bias dps=%.3f,%.3f,%.3f, g=%.4f\n",referenciaInicial[0]*R2D,referenciaInicial[1]*R2D,gv[0],gv[1],gv[2],norm);
  return true;
}

// --------- EKF DE ACTITUD ---------
bool actualizarActitud(const Muestra &m,float dt){
  if(!estimadorIniciado)return false;
  float g[3]={(m.gyro[0]-gyroBias[0])*D2R,-(m.gyro[1]-gyroBias[1])*D2R,-(m.gyro[2]-gyroBias[2])*D2R};
  float ax=m.acc[0],ay=-m.acc[1],az=-m.acc[2];
  normaAcc=sqrtf(ax*ax+ay*ay+az*az);
  float prevRoll=ekf.x[0],prevPitch=ekf.x[1];
  if(!ekf.predict(g,dt))return false;
  if(normaAcc>0.1f){
    if(!ekf.correct(atan2f(-ay,-az),atan2f(ax,sqrtf(ay*ay+az*az)),normaAcc,gravedadInicial))return false;
  }else ekf.Rscale=1000;
  eta[0]=ekf.x[0];eta[1]=ekf.x[1];
  omegaMedida[0]=g[0]-ekf.x[2];omegaMedida[1]=g[1]-ekf.x[3];omegaMedida[2]=g[2];
  for(int i=0;i<3;i++)omega[i]=filtroIniciado?filtrarGyro(omega[i],omegaMedida[i],dt):omegaMedida[i];
  filtroIniciado=true;
  eta[2]=envolver(eta[2]+dt*(sinf(prevRoll)*omegaMedida[1]+cosf(prevRoll)*omegaMedida[2])/cosf(prevPitch));
  return isfinite(eta[2]);
}

// --------- REFERENCIA DEL MATLAB ---------

void calcularReferencia(float t,float d[3],float d_dot[3],float d_ddot[3]){
  (void)t;
  for(int i=0;i<3;i++){d[i]=referenciaInicial[i];d_dot[i]=0;d_ddot[i]=0;}
  // Sin referencia absoluta de rumbo: se regula la velocidad Euler de yaw a cero.
  d[2]=eta[2];
}

// --------- BACKSTEPPING MATRICIAL ---------

bool calcularBackstepping(float t, float dt) {
  if (!isfinite(dt) || dt < 0.001f || dt > 0.05f) return false;
  float phi = eta[0];
  float theta = eta[1];

  float sp = sinf(phi);
  float cp = cosf(phi);
  float st = sinf(theta);
  float ct = cosf(theta);
  float tt = tanf(theta);

  // Proteccion contra singularidad
  if (fabsf(ct) < 0.35f)
    return false;

  // H: matriz cinematica ZYX
  float H[3][3] = {
    {1, sp*tt, cp*tt},
    {0, cp, -sp},
    {0, sp/ct, cp/ct}
  };

  // W = inversa de H
  float W[3][3] = {
    {1, 0, -st},
    {0, cp, sp*ct},
    {0, -sp, cp*ct}
  };

  // Derivada parcial respecto a phi
  float Wphi[3][3] = {
    {0, 0, 0},
    {0, -sp, cp*ct},
    {0, -cp, -sp*ct}
  };

  // Derivada parcial respecto a theta
  float Wtheta[3][3] = {
    {0, 0, -ct},
    {0, 0, -sp*st},
    {0, 0, -cp*st}
  };

  float d[3], d_dot[3], d_ddot[3];

  calcularReferencia(
      t, d, d_dot, d_ddot
  );

  float e[3];
  float etaDot[3] = {0, 0, 0};
  float eDot[3];
  float a[3];

  float alpha[3] = {0, 0, 0};
  float alphaDot[3] = {0, 0, 0};

  // e = eta - eta_d
  for (int i = 0; i < 3; i++) {
    e[i] = eta[i] - d[i];
  }

  e[0] = envolver(e[0]);
  e[2] = 0; // sin error de rumbo absoluto: yaw-rate en la segunda etapa

  // eta_dot = H*omega
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      etaDot[i] +=
          H[i][j]*omega[j];
    }
  }

  // Integracion condicional: se usa el estado del mezclador del ciclo previo.
  const EstadoBanco banco = leerEstadoBanco();
  const bool activo = banco.armado && banco.rcOK && banco.salud &&
                      banco.modo == BACKSTEP && banco.base >= RAMPA_FIN_US;
  float integralDot[3] = {0, 0, 0};
  for (int i = 0; i < 3; ++i) {
    if (!activo || i == 2) {
      integralError[i] = 0.0f;
    } else {
      const float previo = integralError[i];
      // Al saturar, permitir solo descarga sin cruce por cero.
      if (!banco.saturado || previo * e[i] < 0.0f) {
        float nuevo = constrain(previo + e[i]*dt, -LIMITE_INTEGRAL, LIMITE_INTEGRAL);
        if (banco.saturado && nuevo * previo <= 0.0f) nuevo = 0.0f;
        integralError[i] = nuevo;
      }
      integralDot[i] = (integralError[i]-previo)/dt;
    }
  }

  // a = eta_d_dot - K1*e - KI*integralError
  for (int i = 0; i < 3; i++) {
    eDot[i] = etaDot[i]-d_dot[i];

    a[i] = d_dot[i]-K1[i]*e[i]-KI[i]*integralError[i];
    if(i==2) { a[i]=0; eDot[i]=0; } // referencia virtual yaw-rate cero, no yaw angular
  }

  // alpha = W*a
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      alpha[i] += W[i][j]*a[j];
    }
  }

  // z = omega-alpha
  for (int i = 0; i < 3; i++) {
    z[i] = omega[i]-alpha[i];
  }

  // W_dot = Wphi*phiDot + Wtheta*thetaDot
  float Wdot[3][3];

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      Wdot[i][j] =
          Wphi[i][j]*etaDot[0] +
          Wtheta[i][j]*etaDot[1];
    }
  }

  // alpha_dot =
  // Wdot*a + W*(eta_d_ddot-K1*e_dot-KI*integralDot)
  float b[3];

  for (int i = 0; i < 3; i++) {
    b[i] =
        d_ddot[i]-K1[i]*eDot[i]-KI[i]*integralDot[i];
  }

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      alphaDot[i] +=
          Wdot[i][j]*a[j] +
          W[i][j]*b[j];
    }
  }

  // H transpuesta multiplicada por e
  float Hte[3] = {0, 0, 0};

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      Hte[i] += H[j][i]*e[j];
    }
  }

  // cross(omega,J*omega)
  float cruz[3];

  cruz[0] =
      (J[2]-J[1])*omega[1]*omega[2];

  cruz[1] =
      (J[0]-J[2])*omega[0]*omega[2];

  cruz[2] =
      (J[1]-J[0])*omega[0]*omega[1];

  // LEY BACKSTEPPING DEL MATLAB
  //
  // tau = cross(omega,J*omega)
  //     + J*(alpha_dot-H'*e-K2*z)

  for (int i = 0; i < 3; i++) {
    tau[i] = cruz[i] +
        J[i]*(
          alphaDot[i]
          - Hte[i]
          - K2[i]*z[i]
        );

    errorAng[i] = e[i];
    referencia[i] = d[i];

    if (!isfinite(tau[i]))
      return false;
  }

  return true;
}

// --------- VISUALIZACION SERIAL ---------

// CSV a 25 Hz. Mantener el orden de monitor_wifi.py del proyecto V5.
// req1..4 y delta1..4 pertenecen al mismo ciclo de la tarea ESC.
// req: mezcla en us antes de limites. delta: PWM ordenado menos baseAplicada.
// tauR/P/Y son del ciclo del controlador y pueden ser mas recientes.
void graficar(bool sensorOK,bool controlOK){
  EstadoBanco e=leerEstadoBanco();char linea[768];
  int n=snprintf(linea,sizeof(linea),
    "%lu,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.1f,%.4f,%.4f,%lu,%d,%d,%d,%d,%d,%d,%.3f,%d,%d,%d,%d,%lu,%lu,%lu,%.3f,%.3f,%.3f,%.5f,%d,%d,%d,%.3f,%lu,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f\n",
    (unsigned long)micros(),eta[0]*R2D,eta[1]*R2D,
    envolver(eta[0]-referenciaInicial[0])*R2D,(eta[1]-referenciaInicial[1])*R2D,
    omegaMedida[0]*R2D,omegaMedida[1]*R2D,omega[0]*R2D,omega[1]*R2D,
    ekf.x[2]*R2D,ekf.x[3]*R2D,normaAcc,ekf.Rscale,tau[0],tau[1],
    (unsigned long)e.rc[2],e.base,e.baseAplicada,e.salida[0],e.salida[1],e.salida[2],e.salida[3],e.factorCorreccion,
    e.modo,e.motivo,e.ultimoFallo,controlOK&&sensorOK,(unsigned long)erroresI2C,(unsigned long)muestrasInvalidas,(unsigned long)e.edadControlUs,eta[2]*R2D,omegaMedida[2]*R2D,omega[2]*R2D,tau[2],e.saturado,e.armado,HABILITAR_YAW_BANCO,e.factorCorreccion,
    (unsigned long)e.rc[4],e.rcOK,e.salud,
    e.solicitada[0],e.solicitada[1],e.solicitada[2],e.solicitada[3],
    e.correccion[0],e.correccion[1],e.correccion[2],e.correccion[3],gananciaRP());
  if(n>0&&n<(int)sizeof(linea)) {
    publicarWifi(linea, n);
    if(Serial.availableForWrite()>=n) Serial.print(linea);
  }
}

// --------- EJECUCION CON SUPERVISION DE ESC EN TAREA SEPARADA ---------
void invalidarControl() {
  publicarControlBanco(false);
  sensorOK = false;
  controlOK = false;
  limpiarControl();
}

bool prepararIMU() {
  invalidarControl();
  estimadorIniciado = false; filtroIniciado = false; ekf.inicializado=false;
  for (int i = 0; i < 3; ++i) { eta[i] = 0; omega[i] = 0; omegaMedida[i] = 0; referencia[i] = 0; }
  if (!iniciarSensor()) return false;
  if (!calibrarGiroscopio()) {
    Serial.println("# Calibracion fallida: mantener inmovil y revisar comunicacion; reintento automatico");
    return false;
  }
  ultimaMuestraUs = 0;
  ultimoDatoValidoUs = micros();
  ultimoControlUs = ultimoDatoValidoUs - CONTROL_US;
  return true;
}

void setup() {
  // CH343 de COM9 conectado a UART0, RX=44 / TX=43 en DevKitC.
  // platformio.ini fija ARDUINO_USB_CDC_ON_BOOT=0.
  Serial.setTxBufferSize(2048);
  Serial.begin(115200, SERIAL_8N1, 44, 43);
  if (!iniciarBanco()) {
    apagarPWMFatal();
    while (true) { Serial.println("# ERROR: no se pudo iniciar PWM/tarea ESC. Salidas desactivadas."); delay(1000); }
  }
  delay(300);
  Serial.println("# BACKSTEPPING F450: BANCO SIN HELICES");
  Serial.printf("# Banco: diferencial maximo por motor +/-%.0f us, rampa completa a %.0f us.\n",
                LIMITE_DELTA_US, RAMPA_FIN_US);
  Serial.println("# FRD: roll+ baja el lado derecho; pitch+ levanta el frente.");
  Serial.println("# Desde nivel, comprobar en banco los signos con CH5 OFF.");
  Serial.println("# CSV: req1..4 antes de limites; delta1..4 = m1..4 - baseAplicada (us).");
  Serial.printf("# PWM 400 Hz, %d..%d us. M1/2/3/4 = GPIO10/13/12/11. CH3 gas, CH5 armado.\n",ESC_PARO,ESC_TOPE_BANCO);
  Serial.println("# CH5 OFF = 1000 us. CH5 OFF con gas bajo, luego ON con gas bajo para armar.");
  Serial.println("# B: Backstepping (por defecto; CH5 OFF y gas bajo antes de armar); M/5: manual todos; 1..4: individual; X/0: parada.");
  Serial.println("# Motivos: 0=OK, 2=RC invalido, 3=IMU/control invalido (solo B), 4=parado, 5=CH5 OFF/intermedio, 7=espera rearme.");
  Serial.printf("# BACKSTEPPING ESP32-S3 + MPU6050: SDA=%d SCL=%d\n", SDA_PIN, SCL_PIN);
  Serial.printf("# Yaw-rate objetivo cero; salida yaw=%d; asignacion de actuadores provisional salvo identificacion.\n",HABILITAR_YAW_BANCO);
  iniciarWifi();
  // Calibracion simple del giroscopio al arrancar (~2 s, IMU inmovil).
  imuLista = prepararIMU();
  Serial.println("t_us,roll_abs,pitch_abs,roll_rel,pitch_rel,p_raw,q_raw,p_fil,q_fil,bias_p,bias_q,norma_g,R_factor,tauR,tauP,ch3,base,baseAplicada,m1,m2,m3,m4,factorRP,modo,motivo,ultimoFallo,ctrlOK,i2c,invalidas,edadCtrl_us,yaw_rel,r_raw,r_fil,tauY,saturado,armado,yaw_habilitado,factorRPY,ch5,rcOK,salud,req1,req2,req3,req4,delta1,delta2,delta3,delta4,gananciaRP");
  if (!imuLista) Serial.println("# IMU no lista todavia; reintento automatico cada 3 s");
}

void loop() {
  atenderConsolaBanco();
  const EstadoBanco estadoIntegral = leerEstadoBanco();
  if (!estadoIntegral.armado || !estadoIntegral.rcOK || !estadoIntegral.salud ||
      estadoIntegral.modo != BACKSTEP || estadoIntegral.base < RAMPA_FIN_US) {
    for (int i=0; i<3; ++i) integralError[i]=0.0f;
  }
  static uint32_t ultimoReintento = millis();
  static uint32_t ultimoLatido = 0;
  if (millis() - ultimoLatido >= 1000) {
    ultimoLatido = millis();
    informarBanco();
    Serial.printf("# VIVO BACKSTEPPING-F450-KALMAN: tiempo=%lu ms, IMU=%s\n",
                  (unsigned long)millis(), imuLista ? "OK" : "NO LISTA");
  }
  if (!imuLista) {
    invalidarControl();
    EstadoBanco estado=leerEstadoBanco();
    if (!estado.armado && estado.rcOK &&
        (INVERTIR_CH5 ? estado.rc[4]>1700 : estado.rc[4]<1300) &&
        estado.rc[2]<=RX_GAS_BAJO && millis() - ultimoReintento >= 3000) {
      imuLista = prepararIMU();
      ultimoReintento = millis();
    }
    // Telemetria incluso ante fallo: ctrlOK=0; no interpretar angulos como validos.
    if (millis()-ultimaGraficaMs>=GRAFICA_MS) {ultimaGraficaMs=millis();graficar(false,false);}
    delay(1);
    return;
  }

  uint32_t ahora = micros();
  if (uint32_t(ahora - ultimoPollUs) < 1000) { delay(1); return; }
  ultimoPollUs = ahora;
  Muestra m{};
  Lectura r = leerMuestra(m);
  ahora = micros();
  if (r == Lectura::Error || r == Lectura::Saturada) {
    // Una muestra aislada no escribe 1000 us ni reinicia el estimador.
    // La tarea ESC mantiene el ultimo torque valido con los limites del mezclador
    // y controla su edad real; no se renueva el timestamp con datos malos.
    if (r == Lectura::Saturada) ++muestrasSaturadas;
    ++muestrasInvalidas;
  } else if (r == Lectura::OK) {
    ultimoDatoValidoUs = ahora;
    float dt = ultimaMuestraUs ? uint32_t(ahora-ultimaMuestraUs)*1e-6f : 0.01f;
    if (dt > 0.05f || dt < 0.001f) {
      // No inventar dt ni reinicializar actitud mientras motores activos.
      ++muestrasInvalidas; imuLista=false; invalidarControl(); return;
    }
    ultimaMuestraUs=ahora;
    sensorOK=actualizarActitud(m,dt);
    controlOK=sensorOK && calcularBackstepping(millis()*0.001f, dt);
    if (!controlOK) { for (int i=0; i<3; ++i) integralError[i]=0.0f; }
    if (controlOK) {
      ultimoControlUs=ahora;
      publicarControlBanco(true,tau);
    } else {
      ++muestrasInvalidas;
      // No reutilizar torques no finitos ni publicarlos como nuevos.
      // No reinicializar referencia ni estado en vuelo/banco activo.
      if(!ekf.valido()) { imuLista=false; invalidarControl(); }
    }
  }
  uint32_t edad=uint32_t(micros()-ultimoDatoValidoUs);
  if (edad>CONTROL_CADUCA_US) {
    invalidarControl(); estimadorIniciado=false; filtroIniciado=false; ultimaMuestraUs=0;
  }
  // La recuperacion de IMU solo recalibra con CH5 OFF y gas bajo.
  if (edad>200000 || uint32_t(micros()-ultimoControlUs)>200000) imuLista=false;
  if (millis() - ultimaGraficaMs >= GRAFICA_MS) {
    ultimaGraficaMs = millis();
    graficar(sensorOK, controlOK);
  }
  // La tareaBanco escribe PWM fisico y aplica la mezcla solo en modo B.
}
