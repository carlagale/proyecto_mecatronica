// Frogot: interfaz web con botones (19/12/2026)
//
// El ESP32 sirve una pagina en su propia red WiFi («Frogot»): conectate con el movil o el portatil y abre
//     http://192.168.4.1
// Cada boton manda el mismo comando que escribirias en el Monitor Serie o en el terminal WiFi, y debajo sale
// lo que contesta el robot. El boton rojo PARAR manda «x».
//
// Este archivo no sabe nada del resto del firmware: solo guarda lo que el robot escribe y entrega letras como
// si vinieran de un teclado. Por eso vale para cualquier version. En el .ino hacen falta 5 lineas:
//
//   1) arriba, despues de  #include <ArduinoOTA.h>              ->  #include "web_ui.h"
//   2) en SerialYWifi::write(uint8_t c), primera linea          ->  webCapture(c);
//   3) en SerialYWifi::write(const uint8_t* buffer, size_t size)->  webCapture(buffer, size);
//   4) en nextInputChar(), primera linea                        ->  int web = webNextChar(); if (web >= 0) { return web; }
//   5) en setup(), despues de  telnetServer.setNoDelay(true);   ->  webBegin();
//
// El servidor va en una tarea aparte en el nucleo 0 (el del WiFi), asi que no frena el bucle de los servos.
// Solo usa WebServer.h, que viene con el core del ESP32 (no hay que instalar nada).
#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

#define WEB_LOG_SIZE 8192                    // ultimas letras escritas por el robot que se guardan para la pagina
#define WEB_CMD_SIZE 256                     // cola de letras de los botones hacia el firmware

static WebServer webServer(80);
static char webLog[WEB_LOG_SIZE];
static volatile uint32_t webLogTotal = 0;    // letras escritas desde que se encendio
static char webCmd[WEB_CMD_SIZE];
static volatile uint16_t webCmdHead = 0;     // por aqui mete la pagina
static volatile uint16_t webCmdTail = 0;     // por aqui saca el firmware
static char webSendBuffer[WEB_LOG_SIZE + 1];
static uint32_t webBootId = 1;               // cambia en cada encendido: la pagina sabe que el robot se reinicio

// ---- lo que llama el firmware -------------------------------------------------------------------------
// Guarda lo que escribe el robot (se llama desde SerialYWifi::write)
static inline void webCapture(uint8_t c) {
  uint32_t total = webLogTotal;
  webLog[total % WEB_LOG_SIZE] = (char)c;
  webLogTotal = total + 1;
}

static inline void webCapture(const uint8_t* buffer, size_t size) {
  for (size_t i = 0; i < size; i++) {
    webCapture(buffer[i]);
  }
}

// Siguiente letra que ha mandado la pagina, o -1 si no hay (se llama desde nextInputChar)
static inline int webNextChar() {
  uint16_t tail = webCmdTail;
  if (tail == webCmdHead) {
    return -1;
  }
  char c = webCmd[tail];
  webCmdTail = (uint16_t)((tail + 1) % WEB_CMD_SIZE);
  return (uint8_t)c;
}

// ---- pagina -------------------------------------------------------------------------------------------
static const char WEB_PAGE[] PROGMEM = R"FROGOT(<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Frogot</title>
<style>
:root { --fondo:#14181d; --caja:#1f262e; --borde:#33404d; --texto:#e8edf2; --suave:#9fb0c0; --verde:#2f9e5b;
        --azul:#2d6cdf; --gris:#3a4755; --rojo:#d93025; --ambar:#c98a00; }
* { box-sizing:border-box; }
body { margin:0; background:var(--fondo); color:var(--texto); font:16px/1.35 system-ui,sans-serif; }
header { position:sticky; top:0; z-index:5; background:var(--fondo); padding:8px 10px; border-bottom:1px solid var(--borde);
         display:flex; gap:10px; align-items:center; }
header h1 { font-size:18px; margin:0; }
#conexion { font-size:13px; color:var(--suave); flex:1; }
#conexion.mal { color:#ff8a80; }
#parar { background:var(--rojo); font-size:20px; font-weight:700; padding:14px 26px; min-width:44%; }
main { padding:10px; max-width:900px; margin:0 auto; display:grid; gap:10px; }
section { background:var(--caja); border:1px solid var(--borde); border-radius:10px; padding:10px; }
h2 { font-size:14px; margin:0 0 8px; color:var(--suave); text-transform:uppercase; letter-spacing:.05em; }
.fila { display:flex; flex-wrap:wrap; gap:8px; align-items:center; margin-top:8px; }
.fila:first-of-type { margin-top:0; }
.fila span { color:var(--suave); font-size:14px; }
button { border:0; border-radius:8px; color:#fff; background:var(--gris); font:inherit; padding:12px 14px; cursor:pointer; }
button:active { filter:brightness(1.3); }
button.verde { background:var(--verde); } button.azul { background:var(--azul); } button.ambar { background:var(--ambar); }
button.rojo { background:var(--rojo); }
button.grande { font-size:18px; font-weight:600; padding:16px 18px; flex:1 1 140px; }
input, select { background:#0e1216; color:var(--texto); border:1px solid var(--borde); border-radius:8px; font:inherit;
                padding:11px 8px; width:84px; }
select { width:auto; }
#libre { flex:1; width:auto; min-width:120px; }
pre { margin:0; background:#0b0e11; border:1px solid var(--borde); border-radius:8px; padding:8px; height:46vh;
      overflow:auto; font:13px/1.3 ui-monospace,Consolas,monospace; white-space:pre-wrap; word-break:break-word; }
details summary { cursor:pointer; color:var(--suave); font-size:14px; text-transform:uppercase; letter-spacing:.05em; }
details[open] summary { margin-bottom:8px; }
</style>
</head>
<body>
<header>
  <h1>Frogot</h1><div id="conexion">conectando…</div>
  <button id="parar">STOP</button>
</header>
<main>
<section>
  <h2>Principal</h2>
  <div class="fila">
    <button class="grande verde" data-c="walk">Walk</button>
    <button class="grande azul" data-c="rest">Rest</button>
  </div>
  <div class="fila">
    <button class="azul" data-c="prepare">Prepare</button>
    <button class="azul" data-c="climb">Climb</button>
    <button data-c="state">State</button>
    <button data-c="center">Center</button>
    <button class="ambar" data-c="release">Release</button>
  </div>
  <div class="fila">
    <button data-c="steps {pasos}">Steps</button><input id="pasos" type="number" value="3" min="1" max="30">
  </div>
</section>

<section>
  <h2>Salida del robot</h2>
  <pre id="salida"></pre>
  <div class="fila">
    <input id="libre" type="text" maxlength="78" placeholder="otro comando (p. ej. angle ca 90)" autocapitalize="off" autocomplete="off">
    <button id="enviar" class="azul">Enviar</button>
    <button data-c="help">Help</button>
    <button id="limpiar">Limpiar</button>
  </div>
</section>

<section>
  <h2>Láser</h2>
  <div class="fila">
    <button data-c="lidar">Lidar</button>
    <button data-c="viewlidar">Viewlidar</button>
    <span>(se para con STOP)</span>
  </div>
  <div class="fila">
    <button data-c="lidaroffset {offsetlaser}">Lidaroffset</button><input id="offsetlaser" type="number" step="1" placeholder="mm">
    <button data-c="lidaroffset">Lidaroffset ?</button>
  </div>
</section>

<section>
  <h2>Ajustes de la subida y la marcha</h2>
  <div class="fila">
    <button data-c="tilt {inclina}">Tilt</button><input id="inclina" type="number" step="0.5" placeholder="6">
    <button data-c="tilt">Ver</button><span>grados de morro arriba al cruzar</span>
  </div>
  <div class="fila">
    <button data-c="settle {asienta}">Settle</button><input id="asienta" type="number" step="0.5" placeholder="5">
    <button data-c="settle">Ver</button><span>grados de morro abajo al final</span>
  </div>
  <div class="fila">
    <button data-c="back {atras}">Back</button><input id="atras" type="number" step="1" placeholder="0">
    <button data-c="back">Ver</button><span>antebrazos al empujar la pata</span>
  </div>
  <div class="fila">
    <button data-c="hands {manos}">Hands</button><input id="manos" type="number" step="1" placeholder="12">
    <button data-c="hands">Ver</button><span>grados que se levantan al andar</span>
  </div>
  <div class="fila">
    <button data-c="speed {vel}">Speed</button><input id="vel" type="number" step="0.1" min="0.2" max="1.5" placeholder="1">
    <button data-c="speed">Ver</button><span>1 = 40 s, 0.7 = 57 s</span>
  </div>
</section>

<section>
  <h2>Codos (servos de 360)</h2>
  <div class="fila">
    <span>Codo</span>
    <select id="codo"><option value="ci">ci (izquierdo)</option><option value="cd">cd (derecho)</option></select>
    <button data-c="zero">Zero (los dos)</button>
    <button data-c="zero {codo}">Zero (este)</button>
  </div>
  <div class="fila">
    <span>Mover</span>
    <button data-c="step {codo} -10">−10°</button><button data-c="step {codo} -5">−5°</button>
    <button data-c="step {codo} 5">+5°</button><button data-c="step {codo} 10">+10°</button>
  </div>
  <div class="fila">
    <button data-c="slow {codo} {lento}">Slow</button><input id="lento" type="number" step="10" value="180">
    <span>grados, a ráfagas como en la subida</span>
  </div>
  <div class="fila">
    <button data-c="burst {codo} {rafaga}">Burst</button><input id="rafaga" type="number" step="0.05" placeholder="1.0">
    <span>factor = lo que giró de verdad / lo pedido</span>
  </div>
  <div class="fila">
    <button data-c="measure {codo}">Measure</button>
    <button class="azul" data-c="">Marca (cada vuelta)</button>
  </div>
</section>

<section>
  <details>
    <summary>Servo a servo (calibración)</summary>
    <div class="fila">
      <span>Servo</span>
      <select id="servo">
        <option value="hi">hi (hombro izq.)</option><option value="hd">hd (hombro der.)</option>
        <option value="ca">ca (cadera)</option><option value="ro">ro (rodilla)</option>
        <option value="ci">ci (codo izq.)</option><option value="cd">cd (codo der.)</option>
      </select>
    </div>
    <div class="fila">
      <button data-c="angle {servo} {ang}">Angle</button><input id="ang" type="number" step="5" placeholder="grados">
      <button data-c="us {servo} {us}">Us</button><input id="us" type="number" step="10" placeholder="1500">
    </div>
    <div class="fila">
      <button data-c="tune {servo} {ajuste}">Tune</button><input id="ajuste" type="number" step="5" placeholder="us">
      <button data-c="mid {servo} {centro}">Mid</button><input id="centro" type="number" step="1" placeholder="grados">
      <button data-c="inv {servo}">Inv</button>
    </div>
  </details>
</section>

<section>
  <h2>Configuración</h2>
  <div class="fila">
    <button class="verde" data-c="save">Save</button>
    <button data-c="auto">Auto</button>
    <button data-c="ignorebat">Ignorebat</button>
    <button class="rojo" id="borrar">Erase</button>
  </div>
  <div class="fila">
    <button data-c="bat {bat}">Bat</button><input id="bat" type="number" step="0.01" placeholder="V">
    <span>lo que marca el polímetro</span>
  </div>
</section>
</main>
<script>
var salida = document.getElementById('salida');
var conexion = document.getElementById('conexion');
var desde = 0, arranque = '', decodificador = new TextDecoder('utf-8');

function escribe(texto) {
  var abajo = salida.scrollTop + salida.clientHeight >= salida.scrollHeight - 30;
  salida.textContent += texto;
  if (salida.textContent.length > 60000) { salida.textContent = salida.textContent.slice(-40000); }
  if (abajo) { salida.scrollTop = salida.scrollHeight; }
}

function manda(comando) {
  escribe('\n> ' + (comando === '' ? '(marca)' : comando) + '\n');
  fetch('/c?t=' + encodeURIComponent(comando), {cache: 'no-store'}).catch(function () {
    escribe('  (no ha llegado: sin conexion con el robot)\n');
  });
}

// Cambia {id} por lo que haya escrito en la casilla con ese id; si esta vacia, la marca y no manda nada
function monta(plantilla) {
  var falta = null;
  var comando = plantilla.replace(/\{(\w+)\}/g, function (todo, id) {
    var casilla = document.getElementById(id);
    var valor = casilla.value.trim().replace(',', '.');
    if (valor === '') { falta = casilla; }
    return valor;
  });
  if (falta) { falta.focus(); return null; }
  return comando;
}

document.addEventListener('click', function (suceso) {
  var boton = suceso.target.closest('button[data-c]');
  if (!boton) { return; }
  var comando = monta(boton.dataset.c);
  if (comando !== null) { manda(comando); }
});
document.getElementById('parar').addEventListener('click', function () { manda('x'); });
document.getElementById('limpiar').addEventListener('click', function () { salida.textContent = ''; });
document.getElementById('borrar').addEventListener('click', function () {
  if (confirm('¿Borrar la calibración guardada y volver a la de fábrica?')) { manda('erase'); }
});
function mandaLibre() {
  var libre = document.getElementById('libre');
  var texto = libre.value.trim();
  if (texto !== '') { manda(texto); libre.value = ''; }
}
document.getElementById('enviar').addEventListener('click', mandaLibre);
document.getElementById('libre').addEventListener('keydown', function (suceso) {
  if (suceso.key === 'Enter') { mandaLibre(); }
});

function lee() {
  fetch('/log?d=' + desde, {cache: 'no-store'}).then(function (respuesta) {
    var id = respuesta.headers.get('X-Arranque');
    var sigue = parseInt(respuesta.headers.get('X-Sigue'), 10);
    return respuesta.arrayBuffer().then(function (datos) {
      if (arranque !== '' && id !== arranque) {          // el robot se ha reiniciado: se lee desde el principio
        arranque = id; desde = 0;
        escribe('\n--- el robot se ha reiniciado ---\n');
        return;
      }
      arranque = id;
      desde = sigue;
      if (datos.byteLength > 0) { escribe(decodificador.decode(datos, {stream: true})); }
      conexion.textContent = 'conectado'; conexion.className = '';
    });
  }).catch(function () {
    conexion.textContent = 'sin conexión'; conexion.className = 'mal';
  }).then(function () { setTimeout(lee, 300); });
}
lee();
</script>
</body>
</html>
)FROGOT";

// ---- servidor -----------------------------------------------------------------------------------------
// Mete una linea en la cola como si se hubiera tecleado (con su Enter). Si no cabe, no mete nada.
static bool webQueueLine(const char* text) {
  size_t length = strlen(text);
  uint16_t head = webCmdHead;
  uint16_t used = (uint16_t)((head + WEB_CMD_SIZE - webCmdTail) % WEB_CMD_SIZE);
  if (length > 80 || used + length + 2 > WEB_CMD_SIZE) {
    return false;
  }
  for (size_t i = 0; i <= length; i++) {
    char c = (i < length) ? text[i] : '\n';
    if (c == '\r' || (c == '\n' && i < length)) {
      c = ' ';
    }
    webCmd[head] = c;
    head = (uint16_t)((head + 1) % WEB_CMD_SIZE);
  }
  webCmdHead = head;
  return true;
}

static void webHandlePage() {
  webServer.send_P(200, "text/html; charset=utf-8", WEB_PAGE);
}

static void webHandleCommand() {
  bool ok = webQueueLine(webServer.arg("t").c_str());
  webServer.send(ok ? 200 : 503, "text/plain", ok ? "ok" : "cola llena");
}

// Devuelve lo que el robot ha escrito desde la letra numero «d». La pagina lo pide unas 3 veces por segundo.
static void webHandleLog() {
  uint32_t from = strtoul(webServer.arg("d").c_str(), NULL, 10);
  uint32_t total = webLogTotal;
  const uint32_t keep = WEB_LOG_SIZE - 256;              // margen: el robot sigue escribiendo mientras se copia
  if (from > total) {
    from = 0;
  }
  if (total - from > keep) {
    from = total - keep;
  }
  uint32_t count = total - from;
  for (uint32_t i = 0; i < count; i++) {
    webSendBuffer[i] = webLog[(from + i) % WEB_LOG_SIZE];
  }
  webSendBuffer[count] = 0;
  char number[12];
  snprintf(number, sizeof(number), "%lu", (unsigned long)total);
  webServer.sendHeader("X-Sigue", String(number));
  snprintf(number, sizeof(number), "%lu", (unsigned long)webBootId);
  webServer.sendHeader("X-Arranque", String(number));
  webServer.sendHeader("Cache-Control", String("no-store"));
  webServer.send(200, "text/plain; charset=utf-8", webSendBuffer);
}

static void webHandleNotFound() {
  webServer.send(404, "text/plain", "no existe");
}

#if defined(ARDUINO_ARCH_ESP32)
static void webTask(void* unused) {
  (void)unused;
  for (;;) {
    webServer.handleClient();
    vTaskDelay(pdMS_TO_TICKS(4));                          // deja sitio al WiFi y al laser, que van en este nucleo
  }
}
#endif

// En el ESP32 no hace falta llamarla (el servidor va en su tarea). En el PC atiende una peticion.
static inline void webLoop() {
#if !defined(ARDUINO_ARCH_ESP32)
  webServer.handleClient();
#endif
}

// Arranca el servidor (se llama una vez en setup, con el WiFi ya encendido)
static inline void webBegin() {
#if defined(ARDUINO_ARCH_ESP32)
  webBootId = (uint32_t)micros() | 1u;                     // el arranque del WiFi nunca tarda lo mismo
#endif
  webServer.on("/", webHandlePage);
  webServer.on("/c", webHandleCommand);
  webServer.on("/log", webHandleLog);
  webServer.onNotFound(webHandleNotFound);
  webServer.begin();
#if defined(ARDUINO_ARCH_ESP32)
  xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);
#endif
}
