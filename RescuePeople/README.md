# Rescue People · Búsqueda autónoma con un dron

**Irene Martínez** · SJK001 — Cyber-physical and Robotic Intelligent Systems  
Máster Universitario en Sistemas Inteligentes · Universitat Jaume I

El dron despega desde un barco, busca personas en el mar con la cámara inferior y registra sus posiciones para facilitar un rescate posterior. En la ejecución final localizó a **las seis personas del escenario**, completó los 14 puntos del recorrido y aterrizó sobre la plataforma de partida.

| Personas localizadas | Puntos completados | Distancia horizontal estimada | Tiempo real | Estado final |
|:---:|:---:|:---:|:---:|:---:|
| **6 de 6** | **14 de 14** | **382,9 m** | **20 min 09 s** | **LANDED** |

![Resumen final de Unibotics con seis registros, mapa del barrido y dron sobre el barco](SJK001_IreneMartinez/RescuePeople/images/20_mission_complete.png)

*Figura 20. A la izquierda se muestran las posiciones estimadas y las observaciones acumuladas. A la derecha queda visible el recorrido de búsqueda.*

[Ver código](code.py) · [Ejecución](#ejecución) · [Navegación](#navegación) · [Detección facial](#detección-facial) · [Resultados](#resultados)

## Ejecución

Utilicé **Unibotics** con el ejercicio **Drone Rescue People** de Robotics Academy. Las pruebas se realizaron en Windows con Docker Desktop, WSL 2 y Robotics Backend 4.10.3, con ROS 2 Humble, Gazebo y la aceleración por GPU desactivada.

1. Abrir Docker Desktop y esperar a que el motor esté en ejecución.
2. Si todavía no se dispone de la imagen del backend, descargarla desde PowerShell.

   ```powershell
   docker pull jderobot/robotics-backend:latest
   ```

3. Iniciar el backend local y mantener abierta la terminal durante la práctica.

   ```powershell
   docker run --rm -it -p 6080:6080 -p 1108:1108 -p 7163:7163 jderobot/robotics-backend:latest
   ```

4. Entrar en [Unibotics](https://unibotics.org/), seleccionar **Local ROS2 (Robotics Backend 4)** en el perfil y pulsar **Click to connect**.
5. Abrir **Drone Rescue People**, seleccionar el editor de Python y copiar el contenido de [code.py](code.py). Si se ha realizado otro vuelo, reiniciar el escenario para que el dron parta del barco.
6. Pulsar **Play** y dejar que termine la misión. Para comparar tiempos conviene evitar las pausas. El vuelo termina cuando aparecen `MISSION COMPLETE` y `LANDED`. El programa sigue mostrando los resultados hasta que se detiene manualmente.

El script utiliza NumPy y OpenCV junto con los módulos `HAL`, `WebGUI` y `Frequency` del ejercicio. Al arrancar comprueba que puede cargar el clasificador incluido en el simulador, ubicado en `/resources/exercises/rescue_people/haarcascade_frontalface_default.xml`. Si falla la carga, el programa se detiene antes del despegue.

> La etiqueta `latest` puede descargar una versión distinta de la utilizada en las pruebas. Las [instrucciones de instalación de Unibotics](https://unibotics.org/apps/instructions) recogen las opciones de configuración del backend.

## Control de la misión

Organicé el vuelo como una máquina de estados. El dron decide cuándo cambiar de fase a partir de su posición, su velocidad y el estado de aterrizaje. El número de personas encontradas se utiliza para informar del resultado. La búsqueda termina al completar la ruta, incluso si ya se han detectado seis caras.

| Estado | Acción y condición de salida |
|---|---|
| `TAKEOFF` | Despega hasta 3 m. Inicia la navegación cuando el error de altura es inferior a 0,2 m. |
| `NAVIGATING` | Vuela hacia la referencia GPS expresada en metros. Al acercarse a menos de 0,5 m, selecciona el primer punto del barrido. |
| `SEARCHING` | Analiza la cámara inferior y avanza al siguiente punto cuando la distancia horizontal es inferior a 0,5 m. |
| `RETURNING` | Vuelve al origen. Para ordenar el descenso exige una distancia inferior a 0,20 m y una velocidad horizontal inferior a 0,15 m/s. |
| `LANDING` | Espera a que `HAL.get_landed_state()` devuelva 1. |
| `FINISHED` | Detiene el cronómetro y conserva en pantalla el mapa y la tabla de supervivientes. |

El bucle utiliza `Frequency.tick(20)` con una frecuencia objetivo de 20 Hz. Durante la navegación, `HAL.set_cmd_pos()` mantiene una altura de 3 m y una orientación de referencia de 0 radianes. Así el dron puede recorrer las líneas en ambos sentidos sin girar en cada extremo.

<details>
<summary>Figura 1 · Prueba inicial de despegue y cámaras</summary>

![El dron se eleva sobre el barco y la cámara inferior muestra la plataforma verde](images/1_takeoff.webp)

La plataforma verde permitía comprobar la orientación de la cámara inferior. La frontal mostraba principalmente el horizonte, por lo que más adelante sustituí su vista por el mapa de búsqueda.

</details>

## Navegación

### Del GPS al sistema local

El enunciado aporta dos referencias geográficas. La primera fija el origen del vuelo y la segunda indica aproximadamente dónde comenzar la búsqueda.

| Referencia | Latitud | Longitud |
|---|---|---|
| Barco | 40°16′48,2″ N | 3°49′03,5″ O |
| Zona de búsqueda | 40°16′47,23″ N | 3°49′01,78″ O |

Primero convierto los grados, minutos y segundos a grados decimales, con signo negativo para el oeste. Para estas distancias cortas utilizo una aproximación local sobre una Tierra esférica. Con los ángulos en radianes, radio terrestre de 6 371 000 m y latitud media entre ambos puntos, calculo el desplazamiento de este modo.

```python
north = EARTH_RADIUS * delta_lat
east = EARTH_RADIUS * delta_lon * math.cos(mean_lat)
```

En la primera prueba el indicador marcaba **0,00 m de distancia al objetivo**, pero las personas seguían lejos. El dron había alcanzado el punto solicitado. El error estaba en cómo había expresado el destino en los ejes del simulador.

| Primer intento · X norte, Y oeste | Corrección · X este, Y norte |
|---|---|
| ![Llegada a la posición equivocada con distancia cero](images/2_navigation_first_attempt.webp) | ![Llegada a la zona donde aparecen los supervivientes](images/3_navigation_corrected.webp) |
| Figura 2. Posición alcanzada (−29,96, −40,53) m. | Figura 3. Posición alcanzada (40,52, −29,95) m. |

Con la segunda convención, la referencia calculada quedó en **(40,53, −29,96) m** respecto al barco. Los 0,02 m de la figura 3 corresponden al error de navegación hasta esa referencia. Este valor no mide el error al localizar a los supervivientes.

### Planificación del barrido

Las personas están dispersas y algunas quedan fuera del campo de visión al llegar a la referencia GPS. Para explorar la zona, `generate_search_path()` genera los extremos de varias líneas paralelas y alterna el sentido de cada pasada. De esta forma, al acabar una línea solo hay que desplazarse 2 m para iniciar la siguiente.

<details>
<summary>Figuras 4–7 · Distribución de las personas, primeras pasadas y mapa</summary>

![Vista de Gazebo con las personas en distintas orientaciones](images/4_survivors_distribution.webp)

*Figura 4. Distribución de las personas en el agua.*

| Inicio de la exploración | Paso sobre una persona |
|---|---|
| ![Primera trayectoria hacia el extremo del zigzag](images/5_zigzag_search.webp) | ![Cara visible en la cámara inferior a tres metros de altura](images/6_zigzag_search_2.webp) |
| Figura 5. La cámara inferior todavía muestra agua. | Figura 6. La cara ocupa una parte de la imagen al pasar sobre ella. |

![Mapa generado con OpenCV con las pasadas pendientes y el punto objetivo](images/7_navigation_map.webp)

*Figura 7. El mapa permite distinguir el recorrido planificado en gris, el dron en verde y el objetivo en amarillo. Durante el barrido se añade la trayectoria recorrida en azul y se marcan las posiciones confirmadas en rojo.*

</details>

## Detección facial

El primer detector aplicaba Haar Cascades sobre toda la imagen. Al ecualizar el histograma se acentuaban pequeñas variaciones del agua y aparecían rectángulos sobre el mar. Además, al cambiar el ángulo de búsqueda en cada fotograma, el recuadro de una misma cara aparecía y desaparecía.

| Primera versión | Detección sobre una región candidata |
|---|---|
| ![Marcadores falsos acumulados a lo largo del camino del dron](images/8_false_positives.webp) | ![Región candidata en amarillo y cara detectada en verde](images/9_successful_face_detection.webp) |
| Figura 8. Los marcadores rojos reproducían parte de la trayectoria. | Figura 9. El recuadro amarillo delimita la región de interés y el verde indica la detección de Haar. |

La solución fue separar la selección de regiones y la detección facial. En `detect_faces()` proceso cada imagen nueva de la cámara inferior en cuatro pasos.

1. **Separar el agua.** Calculo la diferencia entre rojo y azul y conservo los píxeles con `R − B > 6`. El predominio del azul en el mar sirve para orientar los canales. Una apertura morfológica de 3 × 3 elimina grupos pequeños de píxeles aislados.
2. **Seleccionar regiones.** Obtengo las componentes conectadas y descarto las de menos de 80 píxeles de área o con algún lado menor de 9 píxeles. El color solo propone regiones candidatas.
3. **Probar orientaciones.** Centro cada región en una imagen de 128 × 128 píxeles y pruebo hasta 12 rotaciones, de 0° a 330° en pasos de 30°. Todas se calculan sobre el mismo fotograma. En cuanto una orientación produce una detección válida, dejo de girar esa región.
4. **Recuperar la posición.** Aplico la transformación inversa a las cuatro esquinas del recuadro. Así puedo dibujarlo con la inclinación correcta y calcular el centro de la cara en la imagen original.

El clasificador frontal de OpenCV utiliza `scaleFactor=1.05`, `minNeighbors=3` y tamaños entre 28 × 28 y 104 × 104 píxeles sobre el recorte normalizado. También descarto las detecciones demasiado alejadas del centro del recorte o con esquinas fuera de la imagen original.

<details>
<summary>Figuras 10–14 · Ejemplos con caras laterales, frontales e invertidas</summary>

| P1 · Lateral | P2 · Frontal |
|---|---|
| ![P1 con el rostro girado hacia un lado](images/10_p1_detected.webp) | ![P2 con el rostro vertical](images/11_p2_detected.webp) |
| P3 · Invertida | P4 · Inclinada |
| ![P3 detectada boca abajo](images/12_p3_detected.webp) | ![P4 detectada con inclinación](images/13_p4_detected.webp) |

![Quinto registro en el recorrido inicial de 22 puntos](images/14_.webp)

*Figura 14. La primera versión de la ruta ya había confirmado cinco personas al dirigirse al punto 12 de 22. Los identificadores se asignan por orden de confirmación y pueden cambiar entre vuelos.*

</details>

## Localización y seguimiento

Registrar la posición del dron cada vez que aparecía una cara produjo varios puntos para una misma persona. Para corregirlo, `estimate_position()` calcula cuánto se desvía el centro de la cara respecto al centro de la imagen. Si el rostro se ve a la derecha, por ejemplo, su posición estimada debe quedar a la derecha del dron aunque este todavía no haya pasado por encima.

Para una imagen de ancho $W$, altura de vuelo $z$ y campo de visión horizontal estimado de 60°, utilizo el modelo de cámara estenopeica.

$$
f = \frac{W}{2\tan(60^\circ/2)}, \qquad s = \frac{z}{f}
$$

El factor $s$ convierte el desplazamiento en píxeles a metros. Giro ese desplazamiento con el ángulo de guiñada del dron y lo sumo a su posición local. La estimación supone una cámara vertical y una superficie plana.

Después, `register_faces()` compara cada posición estimada con los registros anteriores.

- Asocia primero las parejas más cercanas, con un radio máximo de **1,25 m**. Dos caras de una misma imagen no pueden actualizar el mismo registro.
- Exige **tres observaciones** para asignar un identificador. Los candidatos pendientes se eliminan si pasan más de 12 fotogramas procesados sin volver a observarlos.
- Actualiza la posición mediante una media acumulada. Los fotogramas consecutivos idénticos no vuelven a sumarse.

Así, una cara que permanece visible durante varias pasadas puede acumular muchas observaciones sin incrementar el contador de personas. Los registros se mantienen en memoria y se muestran al terminar el vuelo.

## Ajuste de la zona de búsqueda

El mapa permitió distinguir dos problemas que en la cámara parecían iguales. Una cara podía quedar sin detectar porque el clasificador fallaba o porque el dron nunca pasaba sobre ella. En el primer barrido había cinco registros y una persona quedaba al oeste de la zona explorada.

| Zona sin cubrir | Comprobación tras ampliar el barrido |
|---|---|
| ![Cruz roja añadida a mano para señalar la zona pendiente al oeste](images/15_missing_one_person.webp) | ![Detección de una persona en el extremo occidental de la zona ampliada](images/16_missing_6th_person.webp) |
| Figura 15. La cruz roja es una anotación manual sobre el mapa. | Figura 16. La nueva ruta permite observar una cara cerca de X = 24,13 m. |

El límite occidental inicial estaba en **X ≈ 30,53 m**. En la ejecución final se estimó la posición más occidental en **X = 23,78 m**, unos 6,75 m más allá de aquel límite. Para ampliar la cobertura desplacé el centro 7 m al oeste y 4 m al sur respecto a la referencia GPS y aumenté el ancho a 34 m. Las posiciones individuales se obtienen durante el vuelo.

![La versión de 18 puntos muestra seis registros al dirigirse al punto 10](images/17_all_survivors_found.webp)

*Figura 17. El recorrido ampliado ya mostraba seis registros con nueve puntos completados. El dron continuó explorando el resto de la zona.*

En la siguiente prueba eliminé las dos pasadas exteriores, una al norte y otra al sur. Al mantener la separación y el centro, las siete líneas interiores permanecieron en las mismas posiciones.

| Configuración | Área | Pasadas | Puntos | Longitud teórica del barrido |
|---|---:|---:|---:|---:|
| Inicial · 20 × 20 m | 400 m² | 11 | 22 | 240 m |
| Ampliada · 34 × 16 m | 544 m² | 9 | 18 | 322 m |
| Final · 34 × 12 m | 408 m² | 7 | 14 | **250 m** |

La longitud del barrido suma las pasadas y los tramos que las unen. En la versión final son **7 × 34 + 6 × 2 = 250 m**. Frente al recorrido ampliado, el ahorro teórico fue de **72 m (22,36 %)**. La prueba final mantuvo los seis registros. Esta comparación mide distancia planificada entre el primer y el último punto del zigzag y excluye la aproximación y el regreso.

## Resultados

### Regreso y aterrizaje

| Regreso al barco | Aproximación a la plataforma |
|---|---|
| ![El dron regresa con seis registros y los catorce puntos completados](images/18_return_to_boat.webp) | ![La plataforma verde ocupa el centro de la cámara antes de iniciar el descenso](images/19_landing.webp) |
| Figura 18. Quedan 38,8 m hasta el barco y el barrido está completo. | Figura 19. El dron está a 0,1 m del origen en horizontal y todavía a 3 m de altura. |

La figura 19 corresponde al instante previo al descenso. La confirmación del aterrizaje aparece en la figura 20, al inicio del documento. La cubierta verde sirve como comprobación visual. El controlador utiliza la posición y la velocidad para decidir cuándo aterrizar.

### Posiciones de la ejecución final

Las coordenadas se expresan en metros respecto al barco, con X positiva hacia el este e Y positiva hacia el norte. La tabla reproduce únicamente los registros del vuelo final de 14 puntos.

| Registro | X (m) | Y (m) | Observaciones |
|:---|---:|---:|---:|
| P1 | 37,77 | −30,53 | 192 |
| P2 | 31,68 | −39,71 | 61 |
| P3 | 41,41 | −39,06 | 135 |
| P4 | 35,98 | −35,07 | 155 |
| P5 | 40,09 | −32,89 | 132 |
| P6 | 23,78 | −34,48 | 66 |
| **Total** | | | **741** |

El sistema agrupó **741 observaciones en seis registros**. P1 acumuló 192 observaciones y P2, 61. La diferencia depende de cuánto tiempo permanece cada cara en el campo de visión y de las veces que se vuelve a observar. El contador de observaciones no expresa la confianza del clasificador.

### Rendimiento y límites de la prueba

- **Cobertura.** El recuento final coincidió con las seis personas del escenario. Este resultado corresponde a una ejecución y no permite calcular la precisión del detector por fotograma.
- **Distancia.** Los **382,9 m** del panel son una estimación del desplazamiento horizontal de la misión completa. El programa acumula tramos a partir de 0,10 m para reducir el efecto de pequeñas oscilaciones. Incluye la ida, la entrada al primer punto, el barrido y el regreso. No incluye el movimiento vertical.
- **Tiempo.** Los **20 min 09 s** se midieron con `time.monotonic()` desde el inicio de la misión hasta la confirmación del aterrizaje. Es tiempo real transcurrido en el equipo. El ritmo de Gazebo varió durante las pruebas, por lo que el ahorro de distancia no implica necesariamente el mismo ahorro de tiempo.
- **Localización.** Las coordenadas son estimaciones. Sin posiciones de referencia independientes no se puede cuantificar su error absoluto. La inclinación del dron, el campo de visión supuesto y la distancia entre personas pueden afectar a la asociación de detecciones.

## Conclusiones

El cambio que permitió encontrar a la persona más alejada fue ampliar la búsqueda hacia el oeste. La comparación entre las rutas también mostró que una zona de 408 m² bien situada podía cubrir a las seis personas, mientras que la primera zona de 400 m² dejaba una fuera. La posición y la forma del área resultaron tan importantes como su superficie.

La combinación de segmentación por color, rotaciones y asociación espacial permitió mantener un registro por persona durante el vuelo documentado. Para comprobar si el método funciona en otras condiciones, repetiría la misión con distintas distribuciones de supervivientes, calibraría la cámara y compararía las posiciones estimadas con las del simulador. También probaría cambios de iluminación, ya que el filtro de color aprovecha el predominio del azul en este escenario.

## Referencias

- [Robotics Academy · Rescue People](https://jderobot.github.io/RoboticsAcademy/exercises/Drones/rescue_people) — objetivo, coordenadas y API del dron.
- [OpenCV · Face Detection using Haar Cascades](https://docs.opencv.org/4.5.5/d2/d99/tutorial_js_face_detection.html) — fundamento del clasificador y parámetros de detección.
- [Unibotics · Instrucciones de instalación](https://unibotics.org/apps/instructions) — configuración del backend local.
