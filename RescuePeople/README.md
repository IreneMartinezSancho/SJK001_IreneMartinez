# Rescue People

**Autora:** Irene Martínez Sancho  
**Asignatura:** SJK001 – Cyber-physical and Robotic Intelligent Systems  
**Máster Universitario en Sistemas Inteligentes**  
**Universitat Jaume I**

---

## 1. Introducción y objetivos

El objetivo de esta práctica consiste en desarrollar un sistema de búsqueda autónoma de personas en el mar mediante un dron, utilizando el entorno de simulación de Unibotics.

El dron parte de un barco de rescate y dispone de unas coordenadas GPS aproximadas de la zona en la que se encuentran los supervivientes. A partir de esta información, debe ser capaz de desplazarse hasta dicha zona, explorarla, detectar las caras de las personas y almacenar sus posiciones para facilitar una posterior operación de rescate.

Para resolver el ejercicio he utilizado Python, OpenCV y las funciones de control y visualización proporcionadas por Unibotics.

Los principales objetivos que me he planteado durante el desarrollo de la práctica han sido los siguientes:

- Realizar el despegue autónomo del dron.
- Convertir las coordenadas GPS a coordenadas locales.
- Diseñar una trayectoria que permita explorar sistemáticamente la zona de búsqueda.
- Detectar las caras de los supervivientes independientemente de su orientación.
- Calcular la posición aproximada de cada persona detectada.
- Evitar contabilizar varias veces al mismo superviviente.
- Representar gráficamente el recorrido y las detecciones en tiempo real.
- Regresar al barco y aterrizar automáticamente al finalizar la búsqueda.
- Obtener un resumen de los resultados de la misión.

He desarrollado la práctica de forma incremental, comprobando el funcionamiento de cada parte antes de incorporar la siguiente. Esto me ha permitido identificar los problemas que iban apareciendo y realizar modificaciones sobre el algoritmo a partir de los resultados obtenidos en el simulador.

---

## 2. Entorno de trabajo y ejecución

Para realizar la práctica he utilizado Unibotics con el ejercicio **Drone Rescue People**, ejecutando el Robotics Backend de forma local mediante Docker Desktop y WSL2 en Windows.

La simulación se ha realizado en Gazebo, sin aceleración gráfica por GPU.

| Herramienta | Utilización |
|---|---|
| Unibotics | Desarrollo y ejecución de la práctica |
| Gazebo | Simulación del dron y del entorno marítimo |
| Python | Implementación del algoritmo |
| OpenCV | Procesamiento de imágenes y detección facial |
| NumPy | Operaciones matriciales y tratamiento de imágenes |
| HAL | Control del dron y acceso a los sensores |
| WebGUI | Visualización de imágenes y resultados |
| Frequency | Regulación de la frecuencia de ejecución |
| Docker Desktop | Ejecución del Robotics Backend |
| ROS 2 Humble | Comunicación con el entorno simulado |

### 2.1. Instrucciones de ejecución

Para ejecutar la práctica es necesario disponer de Docker Desktop y WSL2 configurados correctamente.

En primer lugar, si todavía no se dispone de la imagen del Robotics Backend, se debe descargar mediante el siguiente comando:

```bash
docker pull jderobot/robotics-backend:latest
```

Una vez descargada la imagen, se inicia el contenedor desde la terminal:

```bash
docker run --rm -it -p 6080:6080 -p 1108:1108 -p 7163:7163 jderobot/robotics-backend:latest
```

Es necesario mantener la terminal abierta durante toda la ejecución.

A continuación, se deben seguir estos pasos:

1. Acceder a Unibotics.
2. Seleccionar la opción `Local ROS2 (Robotics Backend 4)` desde el perfil de usuario.
3. Establecer la conexión con el backend local.
4. Acceder al ejercicio `Drone Rescue People`.
5. Seleccionar el editor de Python.
6. Copiar el código de la práctica en el editor.
7. Reiniciar el escenario si se ha realizado una ejecución anterior.
8. Pulsar el botón de ejecución.

Una vez iniciado el programa, el dron realiza toda la misión de forma autónoma, desde el despegue hasta el aterrizaje.

Al finalizar, los resultados permanecen visibles en pantalla para poder consultar las coordenadas de los supervivientes y el recorrido realizado.

---

## 3. Despegue y visualización de las cámaras

El primer paso de la práctica ha sido comprobar el funcionamiento del dron y familiarizarme con las funciones proporcionadas por la API de Unibotics.

Inicialmente, he implementado un pequeño programa que permite despegar desde el barco y mantener una altura de vuelo de 3 metros.

```python
TAKEOFF_HEIGHT = 3.0

HAL.takeoff(TAKEOFF_HEIGHT)
```

He elegido esta altura como punto de partida para poder observar las caras de los supervivientes con suficiente detalle a través de la cámara inferior.

Posteriormente, he obtenido las imágenes de las dos cámaras disponibles en el dron.

```python
frontal_image = HAL.get_frontal_image()
ventral_image = HAL.get_ventral_image()
```

La cámara frontal permite observar el horizonte y el entorno situado delante del dron, mientras que la cámara inferior está orientada hacia el suelo y permite visualizar directamente la superficie del mar.

Para mostrar ambas imágenes he utilizado las funciones de `WebGUI`.

```python
WebGUI.showLeftImage(frontal_image)
WebGUI.showImage(ventral_image)
```

También he utilizado las siguientes funciones para consultar la posición y orientación del dron:

```python
position = HAL.get_position()
yaw = HAL.get_yaw()
```

Esto me ha permitido comprobar que el dron alcanzaba la altura indicada y que se encontraba inicialmente en el origen del sistema de coordenadas local.

<p align="center">
  <img src="./images/1_takeoff.png" width="850">
</p>

<p align="center">
  <em>Figura 1. Despegue del dron y visualización de las cámaras frontal e inferior.</em>
</p>

En la imagen se puede observar cómo el dron se ha elevado sobre el barco y cómo la cámara inferior muestra la plataforma verde desde la que ha despegado.

Una vez comprobado el funcionamiento de ambas cámaras y del control de altura, he comenzado a trabajar en el desplazamiento autónomo hacia la zona de búsqueda.

---

## 4. Conversión de coordenadas GPS y navegación autónoma

### 4.1. Coordenadas proporcionadas

El enunciado de la práctica proporciona las coordenadas GPS del barco de rescate y una posición aproximada de la zona en la que se encuentran los supervivientes.

| Ubicación | Latitud | Longitud |
|---|---|---|
| Barco de rescate | 40°16'48.2" N | 3°49'03.5" W |
| Zona de búsqueda | 40°16'47.23" N | 3°49'01.78" W |

El primer problema que he encontrado es que las funciones de movimiento del dron trabajan con coordenadas locales expresadas en metros, mientras que las coordenadas proporcionadas están expresadas en grados, minutos y segundos.

Por este motivo, ha sido necesario realizar una conversión entre ambos sistemas de coordenadas.

### 4.2. Conversión a grados decimales

En primer lugar, he implementado la función `dms_to_decimal()`, que permite convertir las coordenadas GPS a grados decimales.

La expresión utilizada es la siguiente:

$$
D = G + \frac{M}{60} + \frac{S}{3600}
$$

Donde:

- G representa los grados.
- M representa los minutos.
- S representa los segundos.

En el caso de las coordenadas situadas al oeste o al sur, se cambia el signo del resultado.

```python
def dms_to_decimal(degrees, minutes, seconds, direction):

    value = degrees + minutes / 60 + seconds / 3600

    if direction in ("S", "W"):
        value = -value

    return value
```

### 4.3. Conversión a coordenadas locales

Una vez obtenidas las coordenadas en grados decimales, he calculado la diferencia entre la posición del barco y la posición aproximada de los supervivientes.

Como la distancia entre ambos puntos es relativamente pequeña, he utilizado una aproximación local basada en el radio terrestre.

```python
def gps_to_local(origin_lat, origin_lon, target_lat, target_lon):

    delta_lat = math.radians(target_lat - origin_lat)
    delta_lon = math.radians(target_lon - origin_lon)

    mean_lat = math.radians((origin_lat + target_lat) / 2)

    north = EARTH_RADIUS * delta_lat
    east = EARTH_RADIUS * delta_lon * math.cos(mean_lat)

    return east, north
```

El radio terrestre utilizado ha sido de 6.371.000 metros.

El término correspondiente a la longitud se multiplica por el coseno de la latitud media porque la distancia que representa un grado de longitud depende de la latitud en la que nos encontremos.

De esta forma se obtiene la distancia aproximada que debe recorrer el dron en cada uno de los ejes.

### 4.4. Problema con el sistema de referencia

Durante la primera prueba de navegación, el dron despegaba correctamente y se desplazaba hasta las coordenadas calculadas. Sin embargo, al observar la simulación, comprobé que se estaba alejando de los supervivientes.

En esta primera implementación había utilizado el siguiente sistema de referencia:

```python
x = north
y = -east
```

Esto daba lugar a las siguientes coordenadas de destino:

| Coordenada | Valor |
|---|---:|
| X | -29,96 m |
| Y | -40,53 m |
| Z | 3,00 m |

<p align="center">
  <img src="./images/2_navigation_first_attempt.png" width="850">
</p>

<p align="center">
  <em>Figura 2. Primer intento de navegación hacia la zona de búsqueda.</em>
</p>

Como se puede observar, el programa indicaba que el dron había llegado al destino y que la distancia restante era de 0 metros. Sin embargo, los supervivientes seguían encontrándose lejos de su posición.

Esto me permitió identificar que el problema estaba relacionado con la interpretación de los ejes de coordenadas.

Después de revisar el desplazamiento del dron y realizar varias comprobaciones, modifiqué la conversión para utilizar la siguiente correspondencia:

```python
x = east
y = north
```

De esta forma, el sistema de referencia utilizado en la práctica queda definido como:

| Dirección | Eje |
|---|---|
| Este | +X |
| Oeste | -X |
| Norte | +Y |
| Sur | -Y |
| Arriba | +Z |

Las nuevas coordenadas calculadas fueron las siguientes:

| Coordenada | Valor |
|---|---:|
| X | 40,53 m |
| Y | -29,96 m |
| Z | 3,00 m |

Para realizar el desplazamiento he utilizado la función `HAL.set_cmd_pos()`, indicando las coordenadas de destino, la altura de vuelo y la orientación deseada.

```python
HAL.set_cmd_pos(
    center_x,
    center_y,
    TAKEOFF_HEIGHT,
    0.0
)
```

<p align="center">
  <img src="./images/3_navigation_corrected.png" width="850">
</p>

<p align="center">
  <em>Figura 3. Llegada a la zona de búsqueda después de corregir el sistema de coordenadas.</em>
</p>

En esta segunda prueba, el dron alcanzó una posición de aproximadamente X = 40,52 m e Y = -29,95 m, con una distancia restante al objetivo de 0,02 metros.

Además, en Gazebo ya se podía observar que el dron se encontraba cerca de los supervivientes.

Esta comprobación fue importante para asegurar que la navegación funcionaba correctamente antes de implementar el algoritmo de búsqueda.

---

## 5. Distribución de los supervivientes y estrategia de búsqueda

Una vez alcanzada la zona indicada por las coordenadas GPS, pude observar que los supervivientes se encontraban distribuidos de forma irregular sobre la superficie del mar.

Además, cada persona presentaba una orientación diferente, lo que suponía una dificultad adicional para la posterior detección facial.

<p align="center">
  <img src="./images/4_survivors_distribution.png" width="300">
</p>

<p align="center">
  <em>Figura 4. Distribución de los supervivientes en el escenario de Gazebo.</em>
</p>

Las coordenadas proporcionadas por el enunciado únicamente indican una zona aproximada. Por tanto, desplazar el dron hasta ese punto no es suficiente para localizar a todas las personas.

Era necesario diseñar un algoritmo que permitiera recorrer la superficie de manera ordenada y que aumentara las posibilidades de que todos los supervivientes apareciesen en la cámara inferior.

### 5.1. Algoritmo de búsqueda en zigzag

Para realizar la exploración he implementado una trayectoria en zigzag, también conocida como estrategia de cortacésped o *Boustrophedon*.

Esta estrategia consiste en dividir la zona de búsqueda en diferentes líneas paralelas y recorrerlas alternando el sentido del movimiento.

Cuando el dron alcanza el extremo de una línea, se desplaza hasta la siguiente y comienza a recorrerla en sentido contrario.

He elegido esta estrategia porque permite:

- Explorar la zona de forma sistemática.
- Mantener una separación constante entre las diferentes pasadas.
- Evitar desplazamientos innecesarios entre los extremos del recorrido.
- Modificar las dimensiones de la zona de búsqueda fácilmente.
- Controlar el progreso de la misión mediante puntos de navegación.

### 5.2. Generación de los puntos de navegación

Para generar el recorrido he implementado la función `generate_search_path()`.

Esta función recibe las coordenadas del centro de la zona de búsqueda, su anchura, su altura y la separación entre las diferentes líneas.

Inicialmente, he utilizado los siguientes parámetros:

```python
SEARCH_WIDTH = 20.0
SEARCH_HEIGHT = 20.0
LANE_SPACING = 2.0
```

| Parámetro | Valor inicial |
|---|---:|
| Anchura de búsqueda | 20 m |
| Altura de la zona de búsqueda | 20 m |
| Separación entre pasadas | 2 m |
| Altura de vuelo | 3 m |
| Número de pasadas | 11 |
| Puntos de navegación | 22 |

En primer lugar, se calculan los límites de la zona de búsqueda.

```python
min_x = center_x - width / 2
max_x = center_x + width / 2
min_y = center_y - height / 2
```

A continuación, se calcula el número de intervalos necesarios y se generan los puntos de navegación.

```python
intervals = math.ceil(height / spacing)
actual_spacing = height / intervals

for i in range(intervals + 1):

    y = min_y + i * actual_spacing

    if i % 2 == 0:
        waypoints.extend([(min_x, y), (max_x, y)])
    else:
        waypoints.extend([(max_x, y), (min_x, y)])
```

La condición `i % 2 == 0` permite alternar el sentido de cada pasada.

En las líneas pares, el dron se desplaza desde el límite izquierdo hasta el derecho. En las impares, realiza el recorrido contrario.

De esta forma, la trayectoria se genera automáticamente a partir de los parámetros indicados, sin necesidad de introducir manualmente las coordenadas de cada punto.

### 5.3. Desplazamiento entre puntos

Para comprobar si el dron ha llegado al siguiente punto de navegación he utilizado la distancia euclídea entre su posición actual y la posición objetivo.

$$
d = \sqrt{(x_t-x)^2+(y_t-y)^2}
$$

La implementación es la siguiente:

```python
def calculate_distance(position, target):

    return math.hypot(
        target[0] - position[0],
        target[1] - position[1]
    )
```

He establecido una tolerancia de 0,5 metros.

```python
POSITION_TOLERANCE = 0.5
```

Cuando la distancia es inferior a este valor, se considera que el punto ha sido alcanzado y se selecciona el siguiente.

Esto evita que el dron tenga que alcanzar exactamente cada coordenada antes de continuar con el recorrido.

<p align="center">
  <img src="./images/5_zigzag_search.png" width="850">
</p>

<p align="center">
  <em>Figura 5. Inicio del recorrido autónomo en zigzag.</em>
</p>

Durante las primeras pruebas comprobé que el dron realizaba los desplazamientos correctamente y que las personas comenzaban a aparecer en la cámara inferior.

<p align="center">
  <img src="./images/6_zigzag_search_2.png" width="850">
</p>

<p align="center">
  <em>Figura 6. Visualización de un superviviente a través de la cámara inferior durante la búsqueda.</em>
</p>

Esta prueba también me permitió comprobar que la altura de vuelo de 3 metros proporcionaba imágenes con suficiente detalle para comenzar a trabajar en la detección facial.

---

## 6. Representación gráfica del recorrido

Durante las primeras ejecuciones resultaba complicado comprobar qué zonas había recorrido el dron y cuáles quedaban pendientes de explorar.

La cámara frontal mostraba principalmente el horizonte y la superficie del mar, por lo que decidí aprovechar ese espacio para representar un mapa de navegación en tiempo real.

Para ello he utilizado OpenCV y NumPy, generando una imagen sobre la que se dibujan los diferentes elementos de la misión.

```python
image = np.full(
    (MAP_HEIGHT, MAP_WIDTH, 3),
    (28, 22, 18),
    dtype=np.uint8
)
```

Para representar las posiciones del dron y de los supervivientes es necesario transformar las coordenadas del mundo, expresadas en metros, a coordenadas de imagen, expresadas en píxeles.

```python
def world_to_map(x, y):

    px = int(160 + (x - search_center_x) * MAP_SCALE)
    py = int(145 - (y - search_center_y) * MAP_SCALE)

    return px, py
```

El eje vertical se invierte porque el origen de una imagen se encuentra en la esquina superior izquierda y los valores de la coordenada vertical aumentan hacia abajo.

La escala utilizada es de 7 píxeles por metro.

El mapa incorpora los siguientes elementos:

| Elemento | Representación |
|---|---|
| Posición actual del dron | Círculo verde |
| Siguiente punto de navegación | Círculo amarillo |
| Trayectoria planificada | Líneas grises |
| Trayectoria recorrida | Líneas azules |
| Supervivientes confirmados | Puntos rojos |
| Referencia GPS inicial | Cruz blanca |

También he añadido un panel de información que muestra el estado de la misión, las coordenadas actuales, la altura del dron, el número de supervivientes encontrados y el porcentaje de puntos completados.

<p align="center">
  <img src="./images/7_navigation_map.png" width="850">
</p>

<p align="center">
  <em>Figura 7. Primera implementación del mapa de navegación en tiempo real.</em>
</p>

Para almacenar la trayectoria recorrida, guardo una nueva posición cuando el dron se ha desplazado al menos 25 centímetros respecto al último punto registrado.

```python
if (
    not trajectory or
    calculate_distance(point, trajectory[-1]) >= 0.25
):
    trajectory.append(point)
```

Con esto evito almacenar continuamente posiciones prácticamente idénticas.

La incorporación del mapa ha sido especialmente útil durante el desarrollo de la práctica, ya que me ha permitido identificar problemas relacionados con la cobertura del recorrido y con la aparición de detecciones duplicadas.

---

## 7. Detección facial mediante OpenCV

### 7.1. Primera implementación con Haar Cascades

Una vez comprobado que el dron era capaz de recorrer la zona de búsqueda y visualizar a los supervivientes, he comenzado a implementar la detección facial.

Para ello he utilizado el clasificador Haar Cascade proporcionado en el enunciado de la práctica.

```python
CASCADE_PATH = (
    "/resources/exercises/rescue_people/"
    "haarcascade_frontalface_default.xml"
)

face_detector = cv2.CascadeClassifier(CASCADE_PATH)
```

Este clasificador está previamente entrenado para detectar caras frontales mediante características Haar.

Estas características se basan en diferencias de intensidad entre distintas regiones de una imagen. Por ejemplo, la zona de los ojos suele presentar una intensidad diferente a la de las mejillas o la nariz.

El clasificador analiza las regiones de la imagen mediante una cascada de etapas, descartando progresivamente aquellas que tienen pocas probabilidades de contener una cara.

En la primera implementación convertía la imagen completa a escala de grises, ecualizaba el histograma y aplicaba directamente el clasificador.

```python
gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

gray = cv2.equalizeHist(gray)

faces = face_detector.detectMultiScale(
    gray,
    scaleFactor=1.1,
    minNeighbors=4,
    minSize=(20, 20)
)
```

Sin embargo, durante las primeras pruebas aparecieron varios problemas:

- Se detectaban caras en zonas donde únicamente había agua.
- Algunas caras reales no se detectaban.
- Las detecciones aparecían y desaparecían rápidamente.
- Las personas que estaban giradas presentaban mayores dificultades.
- Se registraban numerosos puntos incorrectos en el mapa.

<p align="center">
  <img src="./images/8_false_positives.png" width="350">
</p>

<p align="center">
  <em>Figura 8. Aparición de falsos positivos durante las primeras pruebas de detección facial.</em>
</p>

En la figura se puede observar cómo los puntos rojos coinciden prácticamente con la trayectoria realizada por el dron.

Esto indicaba que se estaban produciendo detecciones continuamente, incluso en zonas donde no había ninguna persona.

Tras realizar diferentes pruebas, observé que la ecualización del histograma acentuaba las pequeñas variaciones de intensidad presentes en el agua, lo que favorecía la aparición de falsos positivos.

También comprobé que modificar únicamente los parámetros del clasificador no era suficiente para solucionar el problema.

Por este motivo, decidí incorporar una etapa de procesamiento previa a la detección facial.

### 7.2. Segmentación por color

Al observar las imágenes obtenidas por la cámara inferior, pude comprobar que existía una diferencia de color bastante clara entre el agua y las caras de los supervivientes.

El agua presentaba un predominio del canal azul, mientras que las caras contenían una mayor componente rojiza.

Aprovechando esta característica del escenario, he implementado una segmentación por color para seleccionar las regiones que podrían contener una cara.

```python
delta = image[:, :, 2].astype(np.int16) - image[:, :, 0]
```

Esta operación calcula la diferencia entre los canales rojo y azul de cada píxel, teniendo en cuenta el orden de los canales de la imagen.

La conversión a `int16` permite trabajar con diferencias negativas sin provocar desbordamientos al realizar la resta.

También he añadido una comprobación del orden de los canales utilizando el color predominante del entorno.

```python
if np.median(delta[::8, ::8]) > 0:

    delta = -delta
    image = image[:, :, ::-1]
```

A continuación, genero una máscara binaria mediante un umbral seleccionado experimentalmente.

```python
mask = (delta > 6).astype(np.uint8)
```

De esta forma, la mayor parte del agua queda descartada antes de aplicar el clasificador facial.

### 7.3. Operaciones morfológicas y componentes conectadas

La máscara obtenida puede contener pequeños grupos de píxeles aislados que dificulten la identificación de las regiones de interés.

Para eliminarlos he aplicado una operación morfológica de apertura utilizando un kernel de 3 × 3.

```python
kernel = np.ones((3, 3), np.uint8)

mask = cv2.morphologyEx(
    mask,
    cv2.MORPH_OPEN,
    kernel
)
```

La apertura consiste en realizar una erosión seguida de una dilatación. Esto permite eliminar pequeños elementos de ruido y conservar las regiones de mayor tamaño.

Posteriormente, he utilizado la función `connectedComponentsWithStats()` para obtener las diferentes regiones conectadas de la máscara.

```python
stats = cv2.connectedComponentsWithStats(mask)[2]
```

Para cada región se obtiene su posición, anchura, altura y área.

Las regiones demasiado pequeñas se descartan mediante la siguiente condición:

```python
if area < 80 or min(w, h) < 9:
    continue
```

Con este procesamiento previo consigo limitar la búsqueda de caras a determinadas regiones de la imagen y reducir las zonas de agua que se envían al clasificador.

### 7.4. Detección de caras con diferentes orientaciones

Otro de los problemas encontrados durante la práctica ha sido la orientación de los supervivientes.

Al estar flotando sobre el agua, las personas pueden aparecer en cualquier orientación respecto a la cámara del dron. Algunas caras aparecen completamente invertidas y otras presentan diferentes grados de inclinación.

El clasificador utilizado está entrenado principalmente para detectar caras frontales en posición vertical, por lo que ha sido necesario adaptar el procesamiento de las imágenes.

En las primeras pruebas realizaba una rotación diferente en cada iteración del programa. Esto provocaba que una cara se detectara en una iteración y dejara de detectarse en la siguiente, produciendo un efecto de parpadeo.

Para solucionarlo, decidí probar las diferentes orientaciones sobre una misma región de la imagen.

En primer lugar, calculo el centro de la región candidata y normalizo su tamaño.

```python
cx = x + w / 2
cy = y + h / 2

scale = 82 / max(w, h)
```

A continuación, realizo rotaciones en intervalos de 30 grados.

```python
for angle in range(0, 360, 30):

    matrix = cv2.getRotationMatrix2D(
        (cx, cy),
        angle,
        scale
    )

    matrix[:, 2] += [64 - cx, 64 - cy]

    patch = cv2.warpAffine(
        gray,
        matrix,
        (128, 128),
        borderMode=cv2.BORDER_REPLICATE
    )
```

Cada región se transforma en una imagen de 128 × 128 píxeles sobre la que se aplica el clasificador.

Los parámetros finales utilizados son los siguientes:

```python
boxes = face_detector.detectMultiScale(
    patch,
    scaleFactor=1.05,
    minNeighbors=3,
    minSize=(28, 28),
    maxSize=(104, 104)
)
```

| Parámetro | Valor | Función |
|---|---:|---|
| `scaleFactor` | 1.05 | Controla la variación de escala durante la búsqueda |
| `minNeighbors` | 3 | Establece el apoyo mínimo de detecciones vecinas |
| `minSize` | 28 × 28 | Descarta detecciones demasiado pequeñas |
| `maxSize` | 104 × 104 | Limita el tamaño máximo de las caras detectadas |
| Rotación | 30° | Permite analizar diferentes orientaciones |
| Tamaño del recorte | 128 × 128 | Normaliza las regiones candidatas |

Cuando se encuentra una cara válida, se interrumpe el proceso de rotación de esa región para evitar detectarla varias veces desde distintos ángulos.

Finalmente, utilizo la transformación inversa para recuperar las coordenadas de la cara en la imagen original.

```python
inverse = cv2.invertAffineTransform(matrix)

points = cv2.transform(corners, inverse)[0]
```

Esto permite dibujar el recuadro de detección respetando la orientación original de la persona.

### 7.5. Resultados de la detección facial

Después de incorporar la segmentación por color, las operaciones morfológicas y las rotaciones, el comportamiento del detector mejoró considerablemente durante las pruebas realizadas.

Para comprobar el funcionamiento de cada etapa, inicialmente representé dos tipos de recuadros:

- **Amarillo:** región candidata obtenida mediante la segmentación por color.
- **Verde:** cara detectada mediante Haar Cascade.

<p align="center">
  <img src="./images/9_successful_face_detection.png" width="850">
</p>

<p align="center">
  <em>Figura 9. Detección facial correcta mediante segmentación por color y Haar Cascades.</em>
</p>

En esta imagen se puede observar cómo la región amarilla delimita la posible cabeza del superviviente y cómo el clasificador identifica la cara dentro de ella.

Durante las pruebas posteriores también comprobé que la detección se mantenía mientras el dron se desplazaba sobre la persona y que era posible detectar caras con diferentes orientaciones.

Los falsos positivos sobre el agua dejaron de aparecer en las pruebas observadas tras introducir estas modificaciones.

---

## 8. Localización y registro de los supervivientes

Una vez solucionados los principales problemas relacionados con la detección facial, el siguiente paso ha sido calcular la posición de cada superviviente y almacenarla.

### 8.1. Estimación de la posición de una persona

En una primera versión almacenaba directamente las coordenadas del dron cada vez que se detectaba una cara.

Sin embargo, esta estrategia presentaba un problema. Una persona podía aparecer en cualquier parte de la imagen de la cámara inferior y, por tanto, el dron no tenía por qué encontrarse exactamente encima de ella.

Además, mientras el dron avanzaba, la misma cara permanecía visible durante varios fotogramas, generando diferentes posiciones para una única persona.

Para mejorar la estimación he tenido en cuenta los siguientes elementos:

- Posición actual del dron.
- Altura de vuelo.
- Orientación del dron.
- Dimensiones de la imagen.
- Posición del centro de la cara.
- Campo de visión estimado de la cámara.

En primer lugar, calculo el centro de la cara detectada utilizando las cuatro esquinas del recuadro.

```python
height, width = shape[:2]

u, v = corners.mean(axis=0)
```

Posteriormente, estimo la distancia focal de la cámara utilizando un campo de visión horizontal de 60 grados.

```python
focal = width / (
    2 * math.tan(math.radians(CAMERA_HFOV) / 2)
)
```

La expresión utilizada es:

$$
f = \frac{W}{2\tan(\theta/2)}
$$

Donde W representa la anchura de la imagen y θ el campo de visión horizontal estimado.

A partir de la altura del dron y de la distancia focal, calculo la relación aproximada entre píxeles y metros.

```python
meters_per_pixel = float(position[2]) / focal
```

Una vez obtenida esta relación, calculo el desplazamiento de la cara respecto al centro de la imagen.

```python
forward = (height / 2 - float(v)) * meters_per_pixel

left = (width / 2 - float(u)) * meters_per_pixel
```

Finalmente, utilizo la orientación del dron para transformar el desplazamiento al sistema de coordenadas del mundo.

```python
x = position[0] + forward * math.cos(yaw) - left * math.sin(yaw)

y = position[1] + forward * math.sin(yaw) + left * math.cos(yaw)
```

De esta forma, cada detección proporciona una estimación de la posición del superviviente respecto al barco de rescate.

Esta estimación supone que la cámara está orientada verticalmente y que la superficie del agua es aproximadamente plana.

### 8.2. Eliminación de detecciones duplicadas

Uno de los principales problemas de esta práctica es que una misma persona puede ser detectada en numerosos fotogramas y en diferentes pasadas del recorrido.

Si se almacenara cada detección de forma independiente, el número de supervivientes registrados sería muy superior al número real de personas del escenario.

Para evitarlo, he implementado un sistema de asociación basado en la distancia entre las nuevas detecciones y las posiciones almacenadas anteriormente.

Los parámetros utilizados son los siguientes:

```python
MERGE_RADIUS = 1.25
MIN_OBSERVATIONS = 3
```

Cuando se detecta una cara, se calcula la distancia entre su posición estimada y las posiciones de los supervivientes registrados.

El funcionamiento del algoritmo es el siguiente:

1. Se calcula la posición estimada de la nueva detección.
2. Se comparan sus coordenadas con las posiciones registradas anteriormente.
3. Se seleccionan las asociaciones más cercanas dentro de un radio de 1,25 metros.
4. Si existe una asociación válida, se actualiza el registro correspondiente.
5. Si no existe ninguna asociación válida, se crea un nuevo candidato.
6. Cuando un candidato alcanza tres observaciones, se confirma como superviviente y se le asigna un identificador.

También se controla que dos caras detectadas en una misma imagen no puedan actualizar simultáneamente el mismo registro.

Los candidatos que no llegan a confirmarse y dejan de observarse durante más de 12 fotogramas procesados se eliminan.

### 8.3. Actualización de las coordenadas

Para reducir el efecto de pequeñas variaciones en las posiciones calculadas, he utilizado una media acumulada.

Cada vez que se vuelve a detectar una persona, sus coordenadas se actualizan teniendo en cuenta todas las observaciones anteriores.

```python
person["count"] += 1

n = person["count"]

person["position"] = tuple(
    old + (new - old) / n
    for old, new in zip(person["position"], point)
)
```

La expresión matemática utilizada es:

$$
\overline{x}_n = \overline{x}_{n-1} +
\frac{x_n-\overline{x}_{n-1}}{n}
$$

El mismo procedimiento se aplica a la coordenada Y.

Esta implementación permite actualizar la posición media sin necesidad de almacenar todas las coordenadas obtenidas anteriormente.

Además, he incorporado una comprobación para evitar procesar varias veces un mismo fotograma cuando la cámara se actualiza más lentamente que el bucle principal.

```python
if yaw is not None and not np.array_equal(
    previous_image, image
):
```

### 8.4. Comprobación del registro de supervivientes

Una vez implementado el sistema de registro, cada persona confirmada recibe un identificador único dentro de la misión.

Estos identificadores se representan tanto en la imagen de la cámara inferior como en el mapa de navegación.

#### Detección del primer superviviente

<p align="center">
  <img src="./images/10_p1_detected.png" width="800">
</p>

<p align="center">
  <em>Figura 10. Primer superviviente registrado con el identificador P1.</em>
</p>

En esta captura se puede observar cómo el sistema detecta una cara girada y la registra en el mapa de navegación.

#### Detección del segundo superviviente

<p align="center">
  <img src="./images/11_p2_detected.png" width="800">
</p>

<p align="center">
  <em>Figura 11. Detección del segundo superviviente y actualización del contador.</em>
</p>

Al detectar una nueva persona, el contador aumenta y se mantiene la posición del superviviente registrado anteriormente.

#### Detección de una cara invertida

<p align="center">
  <img src="./images/12_p3_detected.png" width="800">
</p>

<p align="center">
  <em>Figura 12. Detección del superviviente P3 con la cara invertida.</em>
</p>

Este ejemplo permite comprobar la utilidad de realizar rotaciones sobre las regiones candidatas, ya que la orientación de la cara es muy diferente de la orientación vertical habitual.

#### Detección de una cara inclinada

<p align="center">
  <img src="./images/13_p4_detected.png" width="800">
</p>

<p align="center">
  <em>Figura 13. Detección del superviviente P4 con una orientación inclinada.</em>
</p>

El recuadro verde conserva la orientación de la cara gracias a la aplicación de la transformación inversa.

#### Registro de cinco supervivientes

<p align="center">
  <img src="./images/14_p5_detected.png" width="800">
</p>

<p align="center">
  <em>Figura 14. Registro de cinco supervivientes durante la primera configuración del recorrido.</em>
</p>

Durante estas pruebas comprobé que, cuando el dron volvía a pasar por encima de una persona registrada anteriormente, se mantenía su identificador y aumentaba el número de observaciones sin incrementar el contador de supervivientes.

Esto permitió corregir el problema inicial de las detecciones duplicadas.

---

## 9. Optimización de la zona de búsqueda

### 9.1. Problema de cobertura

Con la primera configuración del algoritmo de búsqueda, el dron conseguía localizar cinco de los seis supervivientes presentes en el escenario.

Después de observar diferentes ejecuciones y comparar la posición del dron en Gazebo con el mapa generado, comprobé que una de las personas se encontraba fuera de los límites establecidos inicialmente.

<p align="center">
  <img src="./images/15_missing_one_person.png" width="400">
</p>

<p align="center">
  <em>Figura 15. Representación aproximada de la zona que quedaba fuera del recorrido inicial.</em>
</p>

La cruz roja de la imagen es una anotación manual que añadí para señalar la zona en la que estimaba que se encontraba el superviviente que faltaba.

El problema se encontraba en la cobertura de la trayectoria. Aunque el detector facial funcionaba correctamente, el dron no llegaba a pasar suficientemente cerca de esa persona para que apareciera en la cámara inferior.

### 9.2. Ampliación y desplazamiento del recorrido

Para solucionar este problema, modifiqué las dimensiones de la zona de búsqueda y desplacé su centro hacia la zona en la que se concentraban los supervivientes.

```python
SEARCH_WIDTH = 34.0
SEARCH_HEIGHT = 16.0
LANE_SPACING = 2.0
```

```python
search_center_x = center_x - 7.0
search_center_y = center_y - 4.0
```

Con esta modificación, el límite izquierdo del recorrido pasó de aproximadamente 30,53 metros a 16,53 metros en el eje X.

Esto permitió explorar una superficie que anteriormente quedaba fuera de la trayectoria.

<p align="center">
  <img src="./images/16_missing_6th_person.png" width="850">
</p>

<p align="center">
  <em>Figura 16. Detección del superviviente situado en la zona que anteriormente quedaba fuera del recorrido.</em>
</p>

Como se puede observar, el dron detecta una persona situada aproximadamente en la coordenada X = 24,13 metros, confirmando que el límite inicial de la zona de búsqueda era insuficiente.

Después de esta modificación, el algoritmo consiguió localizar a los seis supervivientes del escenario.

<p align="center">
  <img src="./images/17_all_survivors_found.png" width="850">
</p>

<p align="center">
  <em>Figura 17. Localización de los seis supervivientes tras modificar las dimensiones de búsqueda.</em>
</p>

En esta captura se puede observar que el contador ya muestra seis supervivientes cuando el dron se dirige al punto 10 de los 18 puntos planificados.

El número de identificación asignado a cada persona puede variar entre diferentes ejecuciones, ya que depende del orden en el que se confirman las detecciones.

### 9.3. Reducción de desplazamientos innecesarios

Una vez comprobado que el dron era capaz de localizar a las seis personas, observé que algunas de las pasadas exteriores del recorrido se realizaban sobre zonas donde únicamente había agua.

Por este motivo, decidí realizar una última modificación para reducir la superficie explorada y disminuir la distancia recorrida.

Mantuve la anchura de búsqueda y la separación entre las líneas, pero reduje la dimensión vertical de 16 a 12 metros.

```python
SEARCH_WIDTH = 34.0
SEARCH_HEIGHT = 12.0
LANE_SPACING = 2.0
```

De esta forma se eliminan las dos pasadas exteriores del recorrido anterior, manteniendo las siete líneas interiores en las mismas posiciones.

La evolución de los parámetros durante el desarrollo ha sido la siguiente:

| Parámetro | Configuración inicial | Configuración ampliada | Configuración final |
|---|---:|---:|---:|
| Anchura | 20 m | 34 m | 34 m |
| Altura de búsqueda | 20 m | 16 m | 12 m |
| Superficie | 400 m² | 544 m² | 408 m² |
| Separación | 2 m | 2 m | 2 m |
| Número de pasadas | 11 | 9 | 7 |
| Puntos de navegación | 22 | 18 | 14 |
| Distancia teórica del barrido | 240 m | 322 m | 250 m |
| Supervivientes encontrados | 5/6 | 6/6 | 6/6 |

Para calcular la distancia teórica del barrido he tenido en cuenta la longitud de las líneas horizontales y los desplazamientos necesarios para conectar las diferentes pasadas.

$$
D = N \cdot W + (N-1)\cdot S
$$

Donde:

- N es el número de pasadas.
- W es la anchura de la zona de búsqueda.
- S es la separación entre las líneas.

Para la configuración ampliada se obtiene:

$$
D = 9 \cdot 34 + 8 \cdot 2 = 322\ m
$$

Para la configuración final:

$$
D = 7 \cdot 34 + 6 \cdot 2 = 250\ m
$$

La reducción de la distancia planificada del barrido es, por tanto:

$$
\frac{322-250}{322}\cdot100 = 22,36\%
$$

Esta última modificación ha permitido reducir en 72 metros la distancia teórica de exploración, manteniendo la capacidad de localizar a los seis supervivientes.

En estos cálculos únicamente se tiene en cuenta el recorrido en zigzag, sin incluir el desplazamiento desde el barco, la aproximación al primer punto de búsqueda ni el regreso.

---

## 10. Organización del comportamiento mediante una máquina de estados

Para organizar las diferentes fases de la misión he utilizado una máquina de estados.

Esta estructura permite separar las responsabilidades del programa y establecer las condiciones que debe cumplir el dron antes de pasar de una fase a otra.

La máquina de estados final está formada por seis estados principales:

| Estado | Función |
|---|---|
| `TAKEOFF` | Despegue desde el barco |
| `NAVIGATING` | Desplazamiento hacia la zona de búsqueda |
| `SEARCHING` | Exploración, detección y registro de supervivientes |
| `RETURNING` | Regreso al barco |
| `LANDING` | Aterrizaje sobre la plataforma |
| `FINISHED` | Visualización de los resultados finales |

El funcionamiento general del programa se representa en el siguiente diagrama:

```mermaid
flowchart TD
    A[TAKEOFF] --> B{Altura alcanzada}
    B -->|No| A
    B -->|Sí| C[NAVIGATING]
    C --> D{Zona alcanzada}
    D -->|No| C
    D -->|Sí| E[SEARCHING]
    E --> F[Detección y registro]
    F --> G{Recorrido completado}
    G -->|No| E
    G -->|Sí| H[RETURNING]
    H --> I{Sobre el barco y estabilizado}
    I -->|No| H
    I -->|Sí| J[LANDING]
    J --> K{Aterrizaje confirmado}
    K -->|No| J
    K -->|Sí| L[FINISHED]
```

El programa se ejecuta dentro de un bucle principal en el que se consulta continuamente la posición del dron y se realizan las operaciones correspondientes al estado actual.

Para regular la frecuencia de ejecución he utilizado:

```python
Frequency.tick(20)
```

La frecuencia objetivo es de 20 Hz, aunque el rendimiento real también depende de la carga del equipo y del funcionamiento del simulador.

Durante el estado `SEARCHING`, además de controlar el movimiento, se procesan las imágenes de la cámara inferior, se registran los supervivientes y se actualiza el mapa.

He decidido que la búsqueda finalice cuando se hayan recorrido todos los puntos de navegación, independientemente del número de personas encontradas.

De esta forma, el programa no necesita conocer previamente el número de supervivientes presentes en el escenario para decidir cuándo debe regresar al barco.

---

## 11. Regreso autónomo y aterrizaje

Como funcionalidad adicional, una vez completado el recorrido de búsqueda, he implementado el regreso autónomo del dron al punto de partida.

Al considerar el barco como origen del sistema de coordenadas local, su posición se define de la siguiente manera:

```python
HOME = (0.0, 0.0)
```

Cuando el dron alcanza el último punto del recorrido, se modifica el objetivo y se cambia el estado de la misión.

```python
target = HOME
state = "RETURNING"
```

Durante el regreso, el dron mantiene la altura de vuelo y se desplaza hacia las coordenadas iniciales.

También he incorporado al mapa un indicador de la distancia restante hasta el barco.

<p align="center">
  <img src="./images/18_return_to_boat.png" width="850">
</p>

<p align="center">
  <em>Figura 18. Regreso autónomo al barco después de completar los 14 puntos de navegación.</em>
</p>

En esta captura se puede observar que el dron ha completado el 100 % del recorrido, ha localizado a los seis supervivientes y se encuentra a 38,8 metros del barco.

### 11.1. Comprobación de la posición y la velocidad

Para realizar el aterrizaje he establecido dos condiciones adicionales.

El dron debe encontrarse:

- A menos de 0,20 metros del origen en el plano horizontal.
- Con una velocidad horizontal inferior a 0,15 m/s.

Esto permite esperar a que el dron se encuentre suficientemente centrado y estabilizado sobre la plataforma antes de iniciar el descenso.

```python
elif state == "RETURNING" and distance < 0.20:

    velocity = HAL.get_velocity()

    if (
        velocity is not None and
        math.hypot(*velocity[:2]) < 0.15
    ):

        state = "LANDING"
        HAL.land()
```

<p align="center">
  <img src="./images/19_landing.png" width="850">
</p>

<p align="center">
  <em>Figura 19. Posicionamiento del dron sobre la plataforma del barco antes del aterrizaje.</em>
</p>

En la imagen se puede observar que la cámara inferior vuelve a mostrar la plataforma verde del barco y que la distancia horizontal restante es de aproximadamente 0,1 metros.

Una vez enviada la orden de aterrizaje, el programa espera a que el simulador confirme que el dron ha aterrizado mediante la función `HAL.get_landed_state()`.

```python
elif state == "LANDING" and HAL.get_landed_state() == 1:

    elapsed = time.monotonic() - started

    state = "FINISHED"
```

De esta forma, la misión se considera finalizada cuando se ha confirmado el aterrizaje.

---

## 12. Resultados finales

Para poder evaluar el funcionamiento completo de la solución, he implementado una pantalla de resultados que se muestra automáticamente cuando finaliza la misión.

Esta pantalla contiene la siguiente información:

- Número de supervivientes encontrados.
- Número de puntos de navegación completados.
- Porcentaje de recorrido realizado.
- Tiempo real de ejecución.
- Distancia horizontal estimada.
- Coordenadas de cada superviviente.
- Número de observaciones realizadas.
- Mapa final de la zona explorada.
- Confirmación del aterrizaje.

<p align="center">
  <img src="./images/mission_complete.png" width="950">
</p>

<p align="center">
  <em>Figura 20. Finalización de la misión, resultados obtenidos y aterrizaje del dron sobre el barco.</em>
</p>

En el panel izquierdo se muestran los resultados obtenidos durante la ejecución, mientras que en el panel derecho se conserva el mapa con la trayectoria realizada y las posiciones estimadas de los supervivientes.

En la parte inferior se puede observar el dron situado sobre la plataforma del barco después del aterrizaje.

### 12.1. Resultados generales de la misión

Los resultados obtenidos en la ejecución final han sido los siguientes:

| Métrica | Resultado |
|---|---:|
| Supervivientes presentes en el escenario | 6 |
| Supervivientes registrados | 6 |
| Supervivientes localizados | 100 % |
| Puntos de navegación completados | 14/14 |
| Progreso de la búsqueda | 100 % |
| Altura de vuelo configurada | 3 m |
| Superficie de búsqueda planificada | 408 m² |
| Distancia horizontal total estimada | 382,9 m |
| Tiempo real de ejecución | 20 min 09 s |
| Observaciones acumuladas | 741 |
| Regreso autónomo | Completado |
| Aterrizaje | Completado |

### 12.2. Coordenadas de los supervivientes

Las siguientes coordenadas corresponden a los registros obtenidos durante la ejecución final.

Las posiciones están expresadas en metros respecto al punto de partida del dron.

| Superviviente | Coordenada X (m) | Coordenada Y (m) | Observaciones |
|---|---:|---:|---:|
| P1 | 37,77 | -30,53 | 192 |
| P2 | 31,68 | -39,71 | 61 |
| P3 | 41,41 | -39,06 | 135 |
| P4 | 35,98 | -35,07 | 155 |
| P5 | 40,09 | -32,89 | 132 |
| P6 | 23,78 | -34,48 | 66 |
| **Total** | | | **741** |

El número de observaciones representa las veces que una detección facial ha sido asociada al registro de una persona durante la misión.

Por ejemplo, el superviviente P1 ha acumulado 192 observaciones, mientras que P2 ha acumulado 61.

A pesar de realizarse múltiples detecciones sobre las mismas personas, el sistema ha mantenido seis registros finales.

Este resultado permite comprobar el funcionamiento del mecanismo de eliminación de duplicados durante la ejecución realizada.

También resulta interesante observar la posición del superviviente P6, situado en la coordenada X = 23,78 metros.

En la primera configuración, el límite izquierdo del recorrido se encontraba aproximadamente en X = 30,53 metros. Por tanto, esta persona estaba situada unos 6,75 metros más allá del límite inicial, lo que explica por qué no se conseguía localizar durante las primeras pruebas.

### 12.3. Medición del tiempo de ejecución

Para calcular el tiempo transcurrido durante la misión he utilizado la función `time.monotonic()`.

Antes de comenzar el despegue se almacena el instante inicial.

```python
started = time.monotonic()
```

Cuando el simulador confirma que el aterrizaje ha finalizado, se calcula la diferencia respecto al instante inicial.

```python
elapsed = time.monotonic() - started
```

El tiempo obtenido en la ejecución final ha sido de 20 minutos y 9 segundos.

Este valor corresponde al tiempo real transcurrido durante la ejecución del programa, ya que la velocidad de simulación de Gazebo ha variado durante las diferentes pruebas.

La práctica se ha ejecutado sin aceleración gráfica por GPU, por lo que el rendimiento también se ha visto condicionado por los recursos disponibles en el equipo.

### 12.4. Medición de la distancia recorrida

Para calcular la distancia horizontal recorrida he ido acumulando la distancia entre las diferentes posiciones del dron.

```python
step = calculate_distance(point, last_point)

if step >= 0.10:

    distance_m += step
    last_point = point
```

He establecido un desplazamiento mínimo de 0,10 metros para reducir el efecto de pequeñas oscilaciones del dron cuando permanece prácticamente detenido.

La distancia horizontal total estimada durante la misión ha sido de 382,9 metros.

Este valor incluye:

- El desplazamiento desde el barco hasta la zona de búsqueda.
- La aproximación al primer punto del recorrido.
- Las diferentes pasadas del algoritmo en zigzag.
- Los desplazamientos entre las líneas.
- El regreso al barco.

La distancia obtenida es superior a los 250 metros calculados anteriormente porque esos 250 metros corresponden únicamente al barrido teórico de la zona de búsqueda.

---

## 13. Problemas encontrados y soluciones aplicadas

Durante el desarrollo de la práctica han aparecido diferentes problemas que han requerido modificar la implementación inicial.

En la siguiente tabla se resumen los principales problemas encontrados y las soluciones aplicadas.

| Problema encontrado | Solución aplicada |
|---|---|
| El dron se desplazaba en una dirección incorrecta | Corrección del sistema de referencia de las coordenadas |
| Dificultad para visualizar la información de la terminal | Representación de la telemetría mediante OpenCV |
| Dificultad para comprobar las zonas exploradas | Implementación de un mapa de navegación en tiempo real |
| Falsos positivos en el agua | Segmentación por color y eliminación de la ecualización global |
| Presencia de pequeños grupos de píxeles aislados | Aplicación de una apertura morfológica |
| Dificultad para detectar caras giradas | Rotación de las regiones candidatas en intervalos de 30 grados |
| Detecciones intermitentes | Evaluación de las distintas rotaciones sobre un mismo fotograma |
| Diferentes posiciones para una misma persona | Estimación de la posición a partir del centro de la cara |
| Registro repetido de supervivientes | Asociación mediante distancia espacial y media acumulada |
| Procesamiento repetido de imágenes idénticas | Comparación con el fotograma anterior |
| Superviviente situado fuera de la trayectoria | Ampliación y desplazamiento de la zona de búsqueda |
| Recorrido por zonas innecesarias | Reducción de las dimensiones del barrido |
| Riesgo de iniciar el aterrizaje durante el desplazamiento | Comprobación de la distancia y velocidad horizontal |

---

## 14. Limitaciones y posibles mejoras

Aunque se han cumplido los objetivos planteados durante la ejecución final, existen diferentes aspectos que podrían mejorarse.

### Precisión de la localización

La estimación de las coordenadas de los supervivientes depende del campo de visión de la cámara, de la altura del dron y de su orientación.

En esta implementación he utilizado un campo de visión horizontal estimado de 60 grados y he considerado que la cámara está orientada verticalmente.

Una posible mejora sería realizar una calibración de la cámara e incorporar los ángulos de inclinación del dron para obtener posiciones más precisas durante el movimiento.

También sería interesante disponer de las posiciones reales de los supervivientes en el simulador para calcular el error de localización de cada registro.

### Dependencia de las características del escenario

La segmentación por color ha funcionado correctamente en las condiciones del escenario utilizado, aprovechando las diferencias entre el color del mar y el de las caras.

Sin embargo, un cambio importante en la iluminación, en las texturas o en el color del agua podría afectar al comportamiento del detector.

Como posible mejora se podría estudiar la utilización de otros espacios de color, umbrales adaptativos o modelos de detección facial más avanzados.

### Planificación de la búsqueda

Las dimensiones finales de la zona de búsqueda se han ajustado experimentalmente a partir de la distribución observada en el escenario.

En un entorno desconocido sería interesante implementar una estrategia que permitiera ampliar dinámicamente la zona de exploración, por ejemplo, cuando se detectasen personas cerca de los límites del recorrido.

Esto permitiría adaptar el comportamiento del dron a diferentes distribuciones de supervivientes.

### Rendimiento

La realización de múltiples rotaciones y la aplicación del clasificador facial sobre cada región candidata tienen un coste computacional.

Una posible mejora sería aprovechar la orientación de las detecciones anteriores para comenzar la búsqueda por los ángulos que hayan proporcionado mejores resultados recientemente.

También sería interesante comparar el rendimiento de la simulación con y sin aceleración gráfica, así como realizar varias ejecuciones completas para obtener tiempos medios y estudiar la variabilidad de los resultados.

---

## 15. Conclusiones

El desarrollo de esta práctica me ha permitido trabajar de forma conjunta con diferentes conceptos de robótica, navegación autónoma, procesamiento de imágenes y visión por computador.

Una de las partes que más dificultades me ha supuesto ha sido la detección facial. Inicialmente pensaba que sería suficiente con aplicar directamente el clasificador Haar Cascade sobre las imágenes de la cámara inferior. Sin embargo, durante las primeras ejecuciones aparecieron numerosos falsos positivos en el agua y problemas relacionados con la orientación de las personas.

La incorporación de una segmentación previa por color, junto con las operaciones morfológicas y la rotación de las regiones candidatas, ha permitido mejorar el comportamiento del detector en el escenario utilizado.

Otra parte especialmente interesante ha sido la estimación de las posiciones de los supervivientes. Al principio, almacenar directamente la posición del dron provocaba que una misma persona generase numerosos registros durante el desplazamiento. Para solucionar este problema ha sido necesario relacionar las coordenadas de la imagen con las coordenadas del entorno y utilizar un mecanismo de asociación espacial.

La representación gráfica del recorrido también ha resultado fundamental durante el desarrollo. Gracias al mapa he podido comprobar por dónde se desplazaba el dron, identificar las zonas que quedaban sin explorar y modificar la trayectoria para localizar al superviviente que inicialmente quedaba fuera del recorrido.

Después de realizar estos ajustes, he conseguido mantener la detección de las seis personas y reducir un 22,36 % la distancia teórica del barrido respecto a la configuración ampliada.

Finalmente, el dron ha sido capaz de despegar, desplazarse hasta la zona de búsqueda, localizar a los seis supervivientes, almacenar sus coordenadas, evitar registros duplicados y regresar al barco para aterrizar automáticamente.

La ejecución final ha completado los 14 puntos de navegación, con una distancia horizontal estimada de 382,9 metros y un tiempo real de 20 minutos y 9 segundos.

Considero que uno de los principales aprendizajes de esta práctica ha sido comprobar la importancia de integrar correctamente la percepción, la planificación y el control del movimiento. El funcionamiento individual de cada uno de estos componentes no garantiza por sí solo el éxito de la misión, por lo que ha sido necesario evaluar su comportamiento de forma conjunta y realizar diferentes ajustes a partir de los resultados obtenidos en la simulación.
