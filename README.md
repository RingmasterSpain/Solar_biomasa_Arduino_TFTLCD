# Solar_biomasa_Arduino_TFTLCD
Con este código Arduino centraliza el control híbrido biomasa/solar con depósito de acumulación

## Versión 2.4 (12 de diciembre de 2026)

**Aviso:** esta versión compila y está cargada en la placa, pero todavía no se ha probado con fuego ni con sol.

Para que el motor no esté arrancando y parando cada pocos minutos:

- Temperatura mínima de biomasa para arrancar (30 ºC): ya no arranca sin fuego.
- Con fuego, el motor funciona al menos 30 minutos seguidos (antes 3). Con sol sigue en 3 minutos.
- Paradas más tardías: biomasa con 40/temperatura (antes 80/temperatura) y solar con 3 ºC sobre el retorno (antes 5).
- La válvula de fuego sigue abierta mientras el motor está en marcha por biomasa.

## Versión 2.3 (12 de diciembre de 2026)

- Contadores iniciales para una placa nueva: si al arrancar los seis contadores están a 0, se cargan los de la tabla `contadoresIniciales`.
- En la primera carga sobre la 1.9 se toma, de cada contador, el mayor entre lo guardado en la EEPROM y lo apuntado de la pantalla (tabla `valoresPantalla19`).

## Versión 2.2 (diciembre de 2026)

- Antibloqueo: una vez a la semana se activan 10 segundos la válvula de fuego (tres vías) y la de enfriado (desvío a calefacción), cada una solo si en ese momento está desactivada.
- Cálculo de kWh corregido (0,29 kWh por grado con depósito de 250 litros; la 1.9 sumaba 23 veces de más). Al arrancar por primera vez sobre la 1.9, el valor guardado se corrige una sola vez.
- EEPROM: ya no hace falta la librería EEPROMEx. Los datos pasan a celdas nuevas (100-131), solo se escribe lo que cambia y la zona antigua queda intacta como copia.
- Reloj: se cuenta también el tiempo despierto y el tiempo con la alarma sonando.
- Pantalla: sin parpadeo, textos en blanco, contadores en cian, BIOMASA en verde claro y ENFRIA en rojo claro.
- Tres vías: los 10 minutos de espera cuentan siempre desde que para el motor.
- Umbral de biomasa protegido frente a sondas a 0 ºC o menos.
- Corregido el contador de activaciones de la válvula de enfriado, que en la 1.9 no contaba.

Librerías necesarias: TFTLCD, TouchScreen y Adafruit_GFX.

Créditos: autor, David Losada. A partir de la versión 2.2, mejoras programadas con la ayuda de Claude Fable 5.2 (Anthropic).

## Historial de versiones anteriores

* ARCHIVO: Control sistema térmico mixto biomasa-solar
 *   AUTOR: David Losada
 *   FECHA: 8/08/2016
 *   URL: http://miqueridopinwino.blogspot.com.es/2016/08/control-centralizado-del-sistema-mixto-biomasa-solar-con-Arduino.html
 *   Versión 1.8 (7/05/18)
 *   - Se ajustan las temperaturas de conexión y desconexión biomasa y captador para evitar perder energía en tubos por desajustes
 *   - Se ha corregido el código de desconexión en caso de biomasa encendida, para evitar apagar el motor demasiado pronto con brasas
 *   - Se añade aviso de excesiva diferencia entre sondas, indicando en rojo la temperatura y activando alarma
 *   - Mejorada la alarma; se hace intermitente.
 *   - Añadido un 5º termistor en el serpentin biomasa (parte baja) por seguridad; Biomasa2, a veces se calienta antes en la parte inferior
 *   - Corregida la contabilización de horas funcionamiento
 *   - Cambiado el orden en pantalla
 *   - Se indican los KWh ahorrados por energía renovable :) (aproximado)
 *   - Cambiada la forma en que se comprueban temperaturas, dando prioridad real a biomasa (o estamos jodidos)
 *   - Ahora se activa cada 15 días la válvula de enfriado para evitar su agarrotamiento
 *   - Corregidos varios errores
 *   - 10/12/16 Mejorados varios puntos; no contabilizaba horas de motor, y la comprobación de temperaturas no era óptima con depósito
 *   - 12/12/16 Mejorado el código: añadido código para dormir el procesador, reducir los refrescos a lo mínimo necesario y sensor de pellets futuro
 *   - 15/12/16 Corregida la evaluación del tiempo
 *   - 07/01/16 Corregido error en la condición de apagado del motor en caso de activación por el captador solar
 *	 - 18/01/17 Añadido tiempo mínimo de activación motor (se estaba activando intermitentemente en determinados casos)
 *   - 30/01/17 Añado la condición de que estén los sensores de biomasa al menos a cierta temp. para activar el motor, ya que puede que se calienten por el sol en invierno
 *   - 20/03/17 Ajustados valores; con el fuego al principio difTemp era demasiado pequeña.
 *   - 05/05/17 Eliminado el ajuste mínimo de temperatura de activación, era peor el remedio que la enfermedad.
 *   - 07/05/18 Al ver que en caso de mucha temperatura de la biomasa, las diferencias entre temperaturas son mínimas, lo tengo en cuenta ahora al disminuir la temperatura de activación según ésta sube
 *   - Por hacer: 
 *    - Meter código para gestionar un 6º sensor de temperatura en intercambiador de PELLETS.
