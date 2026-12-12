/*
 * ARCHIVO: Control sistema térmico mixto biomasa-solar
 * AUTOR: David Losada (Modificado por Gemini AI 3, corregido puntos 4-7 por Claude Sonnet 4.6)
 * FECHA: 18/02/2026
 * URL: http://miqueridopinwino.blogspot.com.es/2016/08/control-centralizado-del-sistema-mixto-biomasa-solar-con-Arduino.html
 * Versión 2.1 (Optimized Edition - Fix 4-7)
 *
 * MEJORAS v2.1:
 * - Cambio de variable de tiempo a 'unsigned long' para evitar desbordamiento y pérdida de precisión.
 * - Optimización de EEPROM: Solo escribe si el valor ha cambiado (Wear Leveling).
 * - Eliminación de parpadeo en pantalla (refresco inteligente).
 * - Corrección matemática de kWh (Factor 0.29 vs Factor 23).
 * - Gestión correcta de Watchdog en pausas largas.
 *
 * CORRECCIONES v2.1-fix:
 * - [Fix4] Condición reset de timers cambiada de >= a > para evitar reset espurio al arranque del motor.
 * - [Fix5] Condición de refresco inicial cambiada de millis()<8000 a segundos<10 (fiable tras sleep).
 * - [Fix6] Orden de operaciones en cálculo de 'duracion' corregido para evitar desbordamiento.
 * - [Fix7] Eliminado #define pellets 5 (índice fuera de rango, nunca usado).
 *
 * Versión 2.2 (01/12/2026):
 * A partir de esta versión, mejoras programadas con la ayuda de Claude Fable 5.2 (Anthropic).
 * - Antibloqueo: una vez a la semana se activan 10 segundos la válvula de fuego (tres vías) y
 *   la de enfriado (desvío a calefacción), cada una solo si en ese momento está desactivada.
 *   Sustituye a la activación de la válvula de enfriado cada 15 días.
 * - Pantalla: el texto de válvula ya no salta de línea ni pisa la de KWh; caben las cinco
 *   líneas de estadísticas; el texto de válvula se borra de verdad al desactivarse.
 * - Reloj: se cuenta también el tiempo despierto (antes se perdía por división entera) y el
 *   tiempo con la alarma sonando (antes el reloj se paraba).
 * - EEPROM: sin la librería EEPROMEx ni su tope de 10.000 escrituras; los datos pasan a celdas
 *   nuevas (100-131) y la zona antigua (20-68) queda intacta como copia. La corrección de kWh
 *   de la 1.9 (entre 23) se hace una sola vez y no puede repetirse.
 *   Se guardan también los decimales de kWh pendientes.
 * - Tres vías: los 10 minutos de espera cuentan siempre desde que para el motor.
 * - Umbral de biomasa protegido frente a sondas a 0 ºC o menos.
 * - Limpieza de variables y código sin uso.
 * - Colores: textos y temperaturas en blanco (antes amarillo), contadores en cian (antes
 *   azul), BIOMASA en verde claro y ENFRIA en rojo claro. Temperaturas negativas bien alineadas.
 *
 * Versión 2.3 (12/12/2026):
 * - Contadores iniciales para una placa nueva: si al arrancar los seis contadores están a 0,
 *   se cargan los de la tabla 'contadoresIniciales'.
 *
 * Versión 2.4 (12/12/2026):
 * Para que el motor no esté arrancando y parando cada pocos minutos:
 * - Temperatura mínima de biomasa para arrancar (30 ºC): ya no arranca sin fuego.
 * - Con fuego, el motor funciona al menos 30 minutos seguidos (antes 3). Con sol sigue en 3.
 * - Paradas más tardías: biomasa de 4 a 2 (40/temperatura) y solar de 5 a 3 ºC.
 * - La válvula de fuego sigue abierta mientras el motor está en marcha por biomasa (antes
 *   podía cerrarse durante el tiempo mínimo de motor).
 *
 * OBJETIVO: Prototipo control de sistema casero mixto biomasa-solar térmica
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * version 2 as published by the Free Software Foundation.
 */

#define Copyright "Copyright 2016-26 Ringmaster v2.4"

//Librerías
#include <avr/sleep.h>
#include <avr/power.h>
#include <avr/wdt.h>
#include <pin_magic.h>
#include <pin_magic_MEGA.h>
#include <pin_magic_UNO.h>
#include <registers.h>
#include <TFTlcd.h>
#include <TouchScreen.h>

#if defined(__SAM3X8E__)
    #undef __FlashStringHelper::F(string_literal)
    #define F(string_literal) string_literal
#endif

#include <Adafruit_GFX.h>
// EEPROM: se usan directamente las funciones de avr-libc (la librería EEPROMEx ya no hace falta)
#include <avr/eeprom.h>

// DEFINICIÓN PINES PANTALLA
#define LCD_CS A3
#define LCD_CD A2
#define LCD_WR A1
#define LCD_RD A0
#define LCD_RESET A4

#define YP A1 
#define XM A2 
#define YM 7 
#define XP 6 

#define TS_MINX 150
#define TS_MINY 120
#define TS_MAXX 920
#define TS_MAXY 940

TouchScreen ts = TouchScreen(XP, YP, XM, YM, 326);

// COLORES
#define BLACK   0x0000
#define BLUE    0x001F
#define RED     0xF800
#define GREEN   0x07E0
#define CYAN    0x07FF
#define MAGENTA 0xF81F
#define YELLOW  0xFFE0
#define WHITE   0xFFFF
#define ROZ     0xFBE0
#define GRI     0xBDF7
#define VERDE_CLARO 0x97F2 // Texto BIOMASA
#define ROJO_CLARO  0xFC10 // Texto ENFRIA

Adafruit_TFTLCD tft(LCD_CS, LCD_CD, LCD_WR, LCD_RD, LCD_RESET);

// ***************** PARÁMETROS CONFIGURABLES ***********************
const long B = 3850; 
const int resistor = 6800; 
const float voltage = 5.01; // Nota: Idealmente medir Vcc real periódicamente

const byte DtFsolar = 10; 
const byte Dtosolar = 3;    // Parada solar: captador menos de 3 ºC por encima del retorno (antes 5)
const byte DtFbiomasa = 12;
const byte Dtobiomasa = 2;  // Parada biomasa: 40/temperatura (antes 4, es decir 80/temperatura)
const byte minTempBio = 30; // Temperatura mínima de la biomasa para arrancar: por debajo no hay fuego
const byte DtFEnfriar = 47; 
const byte DtoEnfriar = 40; 
const byte TempDesvio = 60; 

const int frecseg = 1; 
const byte difTemp = 40; 
const double ltsdeposito = 250; // Litros reales del depósito
const int minTimeMotor = 180;      // Segundos mínimos de motor en marcha por sol
const int minTimeMotorBio = 1800;  // Segundos mínimos de motor en marcha por biomasa (30 minutos)

#define ledPIN 13 
#define motorPIN 25 
#define valvbioPIN 27 
#define valvenfriaPIN 29 
#define zumbadorPIN 31 
#define primerSensor 11 
#define numeroSensores 5 

float calibTemps[numeroSensores] = {0,0,0,0,0}; 
// Antibloqueo de válvulas (fuego y enfriado) por falta de uso
const unsigned long segAntibloqueo = 7UL*24UL*3600UL; // Cada cuánto se mueven: una semana, en segundos
const byte segActivaAntibloqueo = 10;                 // Segundos que se mantienen activadas

// ***************** VARIABLES ***********************
double Msensores[numeroSensores] = {0,0,0,0,0}; 
double Mtempsens[numeroSensores] = {0,0,0,0,0}; 
const char* Mnombres[]={"Captador:","Biomasa1:","Biomasa2:","Retorno: ","Deposito:"};

#define captador 0 
#define biomasa1 1
#define biomasa2 2
#define retorno  3
#define deposito 4
// [Fix7] Eliminado: #define pellets 5
// 'pellets' era índice 5, fuera del rango del array Mtempsens[5] (índices 0-4) y nunca se usaba.

boolean motorON=false; 
boolean valvula=false; 
boolean tresvias=false;
boolean marchaBiomasa=false; // El motor está en marcha por biomasa (y no solo por sol)

long Mdatos[6] = {0,0,0,0,0,0}; 
const char* MnomDatos[]={"Hrs motor ON","Hrs Arduino","CTR RELE Motor","CTR VALVULA Fuego","CTR VALVULA Enfriar","KWh RENOVABLES"}; 
#define hrsMotorOn 0 
#define hrsArduino 1
#define ctrReleMotor 2
#define ctrValvulaFuego 3
#define ctrValvulaEnfriar 4
#define ctrKWh 5

double tempPrevia=0; 
float kwhParcialAcumulado = 0.0; // Acumulador de decimales de energía

// CÁLCULO FÍSICO REAL: 
// 1 Kcal calienta 1kg de agua 1ºC. 1kWh = 860 Kcal.
// Factor: 250 litros * (1/860) = ~0.29 kWh por cada grado que sube el depósito completo.
const double kwhGrado =  ltsdeposito * (1.0/860.0); 

unsigned long segundosAntibloqueo = 0; // Momento del último antibloqueo de válvulas
const float e = 2.718281828459045;
const float unodivr = 1/(resistor * pow(e,(-B/298.15)));

int grados, decimas;

// *** MEJORA: Cambio a unsigned long para evitar errores de tiempo a largo plazo ***
unsigned long segundos = 0; 
unsigned long millisAnterior = 0; 
unsigned long segundosArduino = 0; 
unsigned long segundosRefresca = 0; 
unsigned long segundosInicioMotor = 0; 
unsigned long restoSegundosMotor = 0; 
unsigned long timeLED = 0; 
unsigned long segundosValvula = 0;
unsigned long milisPendientes = 0; // Milisegundos transcurridos que aún no suman un segundo entero

byte error=0; 

// ***************** EEPROM ***********************
// Zona antigua (versiones 1.9 a 2.1): 6 contadores desde la dirección 20 y su marca en la 65.
// Esta versión NO escribe nunca en ella: queda como copia de los datos antiguos.
#define dirAntigua 20
#define dirMarcaAntigua 65
// Zona nueva (desde la 2.2), en celdas sin usar: 6 contadores (100-123), decimales de kWh
// pendientes (124-127) y marca (128-131).
const int direccionInicial = 100;
#define dirKwhParcial 24
#define dirMarca 28
// Marca de la zona nueva. Mientras no esté escrita, al arrancar se traen los datos de la zona
// antigua. Marcas antiguas: 4011983 = v1.9 (kWh 23 veces de más), 4011984 = v2.0 y
// 4011985 = v2.1 (kWh ya corregidos).
const long MAGIC_NUMBER = 4011986;

// VALORES DE LA PANTALLA CON LA VERSIÓN 1.9, leídos de la foto del 12/12/2026. Solo se usan en
// la primera carga sobre la 1.9. La 1.9 dejaba de guardar en EEPROM a los 208 días seguidos
// encendida, así que lo guardado puede ser más antiguo que lo que mostraba la pantalla: de
// cada contador se toma el mayor de los dos. Van tal cual se veían, con los KWh sin corregir
// (se dividen entre 23 después). Con -1 no se tiene en cuenta.
// Orden: Hrs motor ON, Hrs Arduino, CTR RELE Motor, CTR VALVULA Fuego, CTR VALVULA Enfriar, KWh.
const long valoresPantalla19[6] = {14855, 93696, 192621, 17193, 0, 1283439};

// CONTADORES INICIALES PARA UNA PLACA NUEVA. Si al arrancar los seis contadores están a 0
// (placa recién cambiada, sin datos en su EEPROM), se cargan estos valores y se guardan.
// Si alguno de los seis es distinto de 0, la placa ya tiene sus datos y esta tabla no se usa.
// Son valores ya correctos: los KWh van como se ven en pantalla desde la 2.2, sin dividir.
// Con todo a 0 la tabla no hace nada. Conviene ponerla al día antes de cambiar de placa.
// Valores de la foto del 12/12/2026; los KWh son 1283439 / 23 = 55801.
// Orden: Hrs motor ON, Hrs Arduino, CTR RELE Motor, CTR VALVULA Fuego, CTR VALVULA Enfriar, KWh.
const long contadoresIniciales[6] = {14855, 93696, 192621, 17193, 0, 55801};

// Diferencia de temperatura exigida entre biomasa y retorno: baja según sube la temperatura
// de la biomasa (dt*20/temp). Por debajo de 1 ºC se calcula como si fuera 1 ºC, porque con
// 0 ºC dividiría por cero y con temperaturas negativas el umbral saldría negativo y
// arrancaría el motor con la sonda helada o averiada.
float umbralBiomasa(byte dt, double temp) {
  if (temp < 1.0) { temp = 1.0; }
  return (dt * 20.0) / temp;
}

void setup() {
  Serial.begin(9600);
  Serial.println("Arduino Working OK - Version 2.4");

  // WATCHDOG SETUP (2 Segundos)
  MCUSR &= ~(1<<WDRF);
  WDTCSR |= (1<<WDCE) | (1<<WDE);
  WDTCSR = 1<<WDP2 | 1<<WDP1 | 1<<WDP0; 
  WDTCSR |= _BV(WDIE);
  Serial.println("Watchdog Configurado.");

  Serial.print("TFT size is "); Serial.print(tft.width()); Serial.print("x"); Serial.println(tft.height());
  tft.reset();
  uint16_t identifier = tft.readID();
  // Forzamos identificador común si falla detección
  if(identifier == 0x0154 || identifier == 0x9325 || identifier == 0x9328 || identifier == 0x7575 || identifier == 0x9341 || identifier == 0x8357) {
      // ID válido detectado
  } else {
      identifier = 0x9341; 
  }

  tft.begin(identifier);
  tft.fillRect(0, 0, 320, 240, BLACK);
  tft.setRotation(1);
  tft.setTextSize(2);
  tft.print("    Arduino MEGA 2560");
  tft.setCursor(90, 220);
  tft.println(Copyright);
  
  // Pequeña pausa segura
  for(int i=0; i<20; i++) { delay(100); wdt_reset(); }

  // --- MIGRACIÓN DE DATOS (solo el primer arranque de esta versión) ---
  // Se leen los contadores de la zona antigua, se corrigen los kWh si vienen de la 1.9 y se
  // copian a la zona nueva. La zona antigua no se toca y la marca nueva se escribe lo último:
  // si se va la luz a medias, en el siguiente arranque se repite entera con el mismo
  // resultado, y los kWh no pueden dividirse dos veces.
  if ((long)eeprom_read_dword((uint32_t*)(direccionInicial+dirMarca)) != MAGIC_NUMBER) {
      Serial.println("Primer arranque de esta version. Migrando datos...");
      long marcaAntigua = (long)eeprom_read_dword((uint32_t*)dirMarcaAntigua);
      long valores[6] = {0,0,0,0,0,0}; // EEPROM sin datos reconocibles: se empieza de cero
      float parcial = 0.0;

      if (marcaAntigua == 4011983 || marcaAntigua == 4011984 || marcaAntigua == 4011985) {
          for(int i=0; i<6; i++) {
              valores[i] = (long)eeprom_read_dword((uint32_t*)(dirAntigua+(i*4)));
          }
          if (marcaAntigua == 4011983) {
              // Versión 1.9: entre lo guardado y lo apuntado de la pantalla, el mayor
              for(int i=0; i<6; i++) {
                  if (valoresPantalla19[i] > valores[i]) { valores[i] = valoresPantalla19[i]; }
              }
              // La 1.9 sumaba 6,69 por grado en vez de 0,29: 23 veces de más
              if (valores[ctrKWh] > 0) {
                  Serial.print("KWh corregidos de "); Serial.print(valores[ctrKWh]);
                  parcial = (valores[ctrKWh] % 23) / 23.0; // El resto de la división no se pierde
                  valores[ctrKWh] = valores[ctrKWh] / 23;
                  Serial.print(" a "); Serial.println(valores[ctrKWh]);
              }
          }
          // Un contador negativo no es un dato válido (la 1.9 no ponía a cero el de kWh)
          for(int i=0; i<6; i++) { if (valores[i] < 0) { valores[i] = 0; } }
      }

      for(int i=0; i<6; i++) {
          eeprom_update_dword((uint32_t*)(direccionInicial+(i*4)), (uint32_t)valores[i]);
          wdt_reset();
      }
      eeprom_update_float((float*)(direccionInicial+dirKwhParcial), parcial);
      eeprom_update_dword((uint32_t*)(direccionInicial+dirMarca), (uint32_t)MAGIC_NUMBER);
      Serial.println("Migracion completada.");
  }

  // Cargar datos
  for(int i=0; i<6; i++) {
      Mdatos[i]=(long)eeprom_read_dword((uint32_t*)(direccionInicial+(i*4)));
  }
  // Un contador negativo no es un dato válido: se trata como 0. (La 1.9, en una placa sin
  // usar, dejaba los KWh en -1 porque solo ponía a cero cinco de los seis contadores.)
  for(int i=0; i<6; i++) { if (Mdatos[i] < 0) { Mdatos[i] = 0; } }

  // Placa nueva: con los seis contadores a 0 se parte de los valores de 'contadoresIniciales'
  boolean todosACero = true;
  for(int i=0; i<6; i++) { if (Mdatos[i] != 0) { todosACero = false; } }
  if (todosACero) {
      for(int i=0; i<6; i++) {
          if (contadoresIniciales[i] > 0) {
              Mdatos[i] = contadoresIniciales[i];
              eeprom_update_dword((uint32_t*)(direccionInicial+(i*4)), (uint32_t)Mdatos[i]);
              wdt_reset();
          }
      }
      Serial.println("Contadores a 0: cargados los valores iniciales.");
  }

  // Decimales de kWh pendientes. Si lo leído no es un valor válido (EEPROM sin usar), se parte de 0.
  kwhParcialAcumulado = eeprom_read_float((float*)(direccionInicial+dirKwhParcial));
  if (!(kwhParcialAcumulado >= 0.0 && kwhParcialAcumulado < 1.0)) { kwhParcialAcumulado = 0.0; }

  pinMode(motorPIN, OUTPUT); digitalWrite(motorPIN,LOW);
  pinMode(valvbioPIN, OUTPUT); digitalWrite(valvbioPIN,LOW);
  pinMode(valvenfriaPIN, OUTPUT); digitalWrite(valvenfriaPIN,LOW);
  pinMode(ledPIN, OUTPUT);
  pinMode(zumbadorPIN, OUTPUT); digitalWrite(zumbadorPIN,LOW);
  // Las sondas van a entradas analógicas (A11-A15), que no necesitan pinMode.

  // --- OPTIMIZACIÓN PANTALLA: DIBUJAR ESTRUCTURA FIJA UNA VEZ ---
  tft.setTextWrap(false); // Sin salto de línea automático: un texto largo no pisa la línea siguiente
  tft.fillScreen(BLACK);
  tft.setTextSize(3);
  tft.setCursor(0,0);
  for(int i=0; i<numeroSensores; i++) { 
       tft.setTextColor(WHITE); // Blanco: es lo que más luce con la retroiluminación gastada
       tft.setCursor(0, i*24); // Posicionamos manualmente
       tft.print(Mnombres[i]);  
       tft.setCursor(280, i*24);
       tft.print("C");
  }
  // Etiquetas estadísticas fijas
  tft.setTextSize(2);
  tft.setCursor(0,144);
  tft.setTextColor(GREEN); 
  tft.print(MnomDatos[ctrKWh]); tft.print(": ");
  
  tft.setTextColor(CYAN);
  // Dibujamos las etiquetas de datos una vez (asumiendo posición fija aproximada)
  // Nota: Para simplificar, en el loop se redibujará la parte inferior, 
  // pero la parte superior de temperaturas ahora es mucho más estable.
}

//----------------------------------PROGRAMA PRINCIPAL-------------------------
void loop() {
  millisAnterior = millis(); 

  // --- RECOGIDA SONDAS ---
  for(int i=0; i<numeroSensores; i++) { Msensores[i]=0; }  
  for(int x=0; x<5; x++) {
      for(int i=0; i<numeroSensores; i++) {               
         Msensores[i]=Msensores[i]+analogRead(i+primerSensor);
      }  
      delay(25);
      wdt_reset(); 
  }
  
  for(int i=0; i<numeroSensores; i++) { Msensores[i]=(Msensores[i]/5); }  

  error=0; 
  for(int i=0; i<numeroSensores; i++) { if (Msensores[i]<50) { error++; } }  

  // Conversión a grados
  for(int i=0; i<numeroSensores; i++) {
    float v2 = (voltage*float(Msensores[i]))/1024.0f;  
    float r1 = ((voltage*float(resistor))/v2) - resistor;
    float T = B/log(r1*unodivr);
    Msensores[i]=T-273.15 + calibTemps[i]; 
  }  

  // Comprobar excesos
  for(int i=0; i<numeroSensores; i++) { if (Msensores[i]>95) { error++; } }  

  Mtempsens[0]=Msensores[0];
  Mtempsens[1]=Msensores[2];
  Mtempsens[2]=Msensores[4];
  Mtempsens[3]=Msensores[3];
  Mtempsens[4]=Msensores[1];

  // --- LÓGICA DE CONTROL ---
  // Hay fuego si una sonda de biomasa está a 'minTempBio' o más y supera al retorno en el umbral.
  // Sin el mínimo, el motor arrancaba sin fuego con la caldera templada y el retorno frío.
  boolean fuego1 = (Mtempsens[biomasa1]>=minTempBio) and ((Mtempsens[biomasa1]-Mtempsens[retorno])>= umbralBiomasa(DtFbiomasa,Mtempsens[biomasa1]));
  boolean fuego2 = (Mtempsens[biomasa2]>=minTempBio) and ((Mtempsens[biomasa2]-Mtempsens[retorno])>= umbralBiomasa(DtFbiomasa,Mtempsens[biomasa2]));
  if (fuego1 or fuego2) {
    valvula=true;
    motorON=true;
  }
  else { 
    if ((Mtempsens[biomasa1]-Mtempsens[retorno])<= umbralBiomasa(Dtobiomasa,Mtempsens[biomasa1]) and (Mtempsens[biomasa2]-Mtempsens[retorno])<= umbralBiomasa(Dtobiomasa,Mtempsens[biomasa2])) {
      motorON=false;
      valvula=false;
    }
    if ((Mtempsens[captador]-Mtempsens[deposito])>= DtFsolar) { 
      motorON=true;
      }
    if ((Mtempsens[captador]-Mtempsens[retorno])< Dtosolar and valvula==false) {
      motorON=false;
    } 
   }

  // --- GESTIÓN MOTOR Y CÁLCULO ENERGÍA ---
  if (valvula==true) { marchaBiomasa=true; } // Con fuego, el tiempo mínimo de motor es el largo
  if (motorON==true) {
      if (digitalRead(motorPIN)==LOW) {
        Mdatos[ctrReleMotor]++;
        tempPrevia=Mtempsens[deposito]; 
        segundosInicioMotor=segundos; 
      }
      digitalWrite(motorPIN,HIGH);
  }
  else  {
    if (digitalRead(motorPIN)==HIGH) {
      // Tiempo mínimo en marcha: 30 minutos si ha habido fuego en este arranque, 3 si solo sol.
      // Con fuego conviene evacuar el calor de seguido en vez de arrancar y parar.
      if ((segundos-segundosInicioMotor)<(unsigned long)(marchaBiomasa ? minTimeMotorBio : minTimeMotor)) {
        motorON=true;
      }
      else {
        // Cálculo de energía acumulada con decimales
        if (Mtempsens[deposito]>tempPrevia) {
          double energiaCiclo = (Mtempsens[deposito]-tempPrevia)*kwhGrado; 
          
          kwhParcialAcumulado += energiaCiclo;
          
          if (kwhParcialAcumulado >= 1.0) {
              int enteros = int(kwhParcialAcumulado);
              Mdatos[ctrKWh] = Mdatos[ctrKWh] + enteros;
              kwhParcialAcumulado = kwhParcialAcumulado - enteros;
          }
        }
        // Los 10 minutos de espera de la tres vías cuentan siempre desde que para el motor
        // (antes solo si el depósito había ganado temperatura, y si no, se cerraba al momento).
        segundosValvula=segundos;
        digitalWrite(motorPIN,LOW);
        marchaBiomasa=false;
        }
      }
  }

  // La tres vías está abierta con fuego y mientras el motor siga en marcha por biomasa (tiempo
  // mínimo incluido); después, 10 minutos más desde que para el motor.
  if (valvula==true or (marchaBiomasa==true and digitalRead(motorPIN)==HIGH)) { tresvias=true; }
  else if ((segundos-segundosValvula)>=600) { tresvias=false; }

  if (tresvias==true) {
      if (digitalRead(valvbioPIN)==LOW) { Mdatos[ctrValvulaFuego]++; }
      digitalWrite(valvbioPIN, HIGH);
  } else  {
      digitalWrite(valvbioPIN,LOW);
  }

  // --- VÁLVULA ENFRIADO ---
  if (((Mtempsens[deposito]> DtFEnfriar) and motorON==true) or (motorON==true and Mtempsens[biomasa1]>TempDesvio)) {
      if (digitalRead(valvenfriaPIN)==LOW) { 
        Mdatos[ctrValvulaEnfriar]++; 
      }
    digitalWrite(valvenfriaPIN,HIGH);
  }
  else { 
      if ((Mtempsens[biomasa1]<(TempDesvio-5) and Mtempsens[deposito]< DtoEnfriar) or motorON==false ) {
      digitalWrite(valvenfriaPIN,LOW);
    }
  }

  // --- ANTIBLOQUEO DE VÁLVULAS ---
  // Cada 'segAntibloqueo' (una semana) se activan 'segActivaAntibloqueo' segundos las dos
  // válvulas (fuego y enfriado) para que no se agarroten. Solo se mueve la que en ese momento
  // está desactivada: la que ya está activada se está usando y no lo necesita.
  // No se cuentan en los contadores CTR VALVULA.
  if ((segundos - segundosAntibloqueo) >= segAntibloqueo) {
    segundosAntibloqueo = segundos;
    boolean moverFuego   = (digitalRead(valvbioPIN)==LOW);
    boolean moverEnfriar = (digitalRead(valvenfriaPIN)==LOW);

    if (moverFuego or moverEnfriar) {
      Serial.println("Antibloqueo valvulas...");
      if (moverFuego)   { digitalWrite(valvbioPIN,HIGH); }
      if (moverEnfriar) { digitalWrite(valvenfriaPIN,HIGH); }

      // Espera troceada para no dejar pasar el periodo del watchdog
      for(int w=0; w<(segActivaAntibloqueo*10); w++) {
        delay(100);
        wdt_reset();
      }

      // Se devuelven a reposo solo las que hemos movido nosotros
      if (moverFuego)   { digitalWrite(valvbioPIN,LOW); }
      if (moverEnfriar) { digitalWrite(valvenfriaPIN,LOW); }
    }
  }

  // --- ACTUALIZACIÓN PANTALLA SIN PARPADEO ---
  // [Fix5] Condición de refresco inicial: 'segundos < 10' en lugar de 'millis() < 8000'.
  // millis() se congela durante el sleep y no es fiable como indicador de primer arranque.
  if ((segundos-segundosRefresca)>=3600 || segundos < 10) {
      segundosRefresca=segundos;

      // Imprimimos valores estadísticos usando color de fondo para borrar lo previo
      tft.setTextSize(2);
      
      // KWh
      tft.setCursor(192, 144); // Justo detrás de "KWh RENOVABLES: " (16 caracteres de 12 px)
      tft.setTextColor(GREEN, BLACK);
      tft.print(Mdatos[ctrKWh]); tft.print("   "); // Espacios extra para limpiar dígitos viejos

      // Resto de estadísticas: 5 líneas de 16 px desde y=160 (la última acaba en 240, el alto de la pantalla)
      tft.setTextColor(CYAN, BLACK);
      int yPos = 160;
      for(int i=0; i<5; i++) { // Los 5 primeros datos de Mdatos; el sexto (kWh) va en su línea
            tft.setCursor(0, yPos);
            tft.print(MnomDatos[i]);
            tft.print(": ");
            tft.print(Mdatos[i]); tft.print("   ");
            yPos += 16;
      }
  }

  // Temperaturas (Actualización frecuente)
  tft.setTextSize(3);
  for(int i=0; i<numeroSensores; i++) {
      
      // Borrado inteligente: Imprimir el valor anterior en NEGRO, o usar fondo (mejor fondo)
      tft.setCursor(162,i*24);
      
      if (Mtempsens[i]<=-270) { 
          tft.setTextColor(RED, BLACK);
          tft.print("ERROR "); // Espacio final para borrar el sexto carácter de una temperatura anterior
      }
      else {
        // Lógica de color de temperatura
        uint16_t colorTemp = WHITE;
        if ((i==captador) || (i==biomasa1) || (i==biomasa2)) { 
          if ((Mtempsens[i]-Mtempsens[i+1])>difTemp) {
            colorTemp = RED; 
            error++; 
          }
        }
        
        tft.setTextColor(colorTemp, BLACK);
        
        grados=int(Mtempsens[i]);
        // Alineación: hueco delante solo de 0 a 9 grados. Los negativos ya llevan el signo; con
        // el hueco, "-12,5" ocuparía 7 caracteres y borraría parte de la "C" de la derecha.
        if (grados==0 && Mtempsens[i]<0) { tft.print("-"); } // Entre -0,9 y -0,1 el signo se perdía
        else if (grados>=0 && grados<10) { tft.print(" "); }
        tft.print(grados); tft.print(",");
        decimas=(Mtempsens[i]-grados)*10;
        tft.print(abs(decimas)); tft.print(" "); // Espacio final por si bajamos de 3 a 2 dígitos
      }
  }

  // AVISOS TEXTO
  // Sobrescribimos en el mismo sitio. La línea entera son 9 + 8 = 17 caracteres de 18 px
  // (306 de los 320 px de ancho): no puede ser más larga o se sale de la pantalla.
  tft.setCursor(0,120); tft.setTextSize(3);
  if (motorON==true) {
    tft.setTextColor(RED, BLACK); tft.print("MOTOR ON "); // Espacio final para borrar la "F" de "OFF"
  }
  else {
      tft.setTextColor(GREEN, BLACK); tft.print("MOTOR OFF");
    }

  // Estado Válvulas (Añadimos al lado)
  // El color de fondo tiene que ser distinto del de texto: si son iguales la librería no
  // pinta el fondo y los espacios no borran nada.
  if (digitalRead(valvenfriaPIN)==HIGH) {
    tft.setTextColor(ROJO_CLARO, BLACK); tft.print(" ENFRIA ");
  }
  else if (digitalRead(valvbioPIN)==HIGH) {
    tft.setTextColor(VERDE_CLARO, BLACK); tft.print(" BIOMASA");
  } else {
    tft.setTextColor(WHITE, BLACK); tft.print("        "); // Borrar texto válvula si no hay
  }
  
  // _______________________________ GUARDADO TIEMPOS _______________________________________
  if (motorON==false and segundosInicioMotor>0) { 
    // [Fix6] Orden de operaciones corregido: primero la resta (que es segura con unsigned long
    // incluso con desbordamiento), luego la suma del resto acumulado.
    // El orden anterior (segundos + restoSegundosMotor - segundosInicioMotor) podía desbordar
    // en la suma intermedia si segundos estaba cerca del límite de unsigned long.
    unsigned long duracion = (segundos - segundosInicioMotor) + restoSegundosMotor;
    Mdatos[hrsMotorOn] += duracion / 3600;
    restoSegundosMotor = duracion % 3600;
    segundosInicioMotor = 0;
  }

  // --- GUARDADO EEPROM ---
  if ((segundos-segundosArduino)>=(3600*3)) {
       Serial.println("Chequeo periodico 3h...");
       Mdatos[hrsArduino] += 3;
       segundosArduino = segundos;

      // Guardado directo con las funciones 'update' de avr-libc: solo escriben los bytes que
      // cambian y no pasan por el tope de 10.000 escrituras por arranque de EEPROMEx, que al
      // alcanzarse dejaba de guardar sin avisar.
      for(int i=0; i<6; i++) {
         eeprom_update_dword((uint32_t*)(direccionInicial+(i*4)), (uint32_t)Mdatos[i]);
         wdt_reset();
        }
      eeprom_update_float((float*)(direccionInicial+dirKwhParcial), kwhParcialAcumulado);
      wdt_reset();
  }

  // LED
  if ((segundos-timeLED)>2) {
      digitalWrite(ledPIN,HIGH); 
      timeLED=segundos;
  }
  else { digitalWrite(ledPIN,LOW); }

  wdt_reset(); 

  // Sleep y Alarma
  if (error>0) { 
    for(int i=0; i<frecseg; i++) { 
      digitalWrite(zumbadorPIN,HIGH);
      delay(300); wdt_reset();
      digitalWrite(zumbadorPIN,LOW);
      delay(700); wdt_reset();
      }
    }
  else {
      digitalWrite(zumbadorPIN,LOW);

      for(int i=0; i<frecseg; i++) {
          enterSleep();
          // Nos despierta la interrupción del watchdog a los 2 segundos aprox.
          // Durante el sleep millis() está parado, así que ese tiempo se suma aparte.
          milisPendientes += 2000;
      }
  }

  // --- RELOJ ---
  // Tiempo despierto de esta vuelta (lecturas, pantalla, pitidos de alarma, antibloqueo...),
  // medido con millis(). Se acumula en milisegundos y solo se pasan a 'segundos' los enteros:
  // así no se pierde la fracción de cada vuelta ni se para el reloj mientras suena la alarma.
  milisPendientes += millis() - millisAnterior;
  segundos += milisPendientes / 1000;
  milisPendientes %= 1000;
}

// INTERRUPCIONES
ISR(WDT_vect) { }

void enterSleep(void) {
  set_sleep_mode(SLEEP_MODE_PWR_DOWN); 
  sleep_enable();
  sleep_mode();
  sleep_disable(); 
  power_all_enable();
}
