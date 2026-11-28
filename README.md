# gps_n8m_ros2
## gps_nmea_navsat_ros2

Paquete ROS 2 para leer sentencias NMEA desde un GPS por puerto serial y publicar información de navegación.

## Qué publica

El nodo `nmea_serial_node` publica estos topics:

- `/fix` -> `sensor_msgs/msg/NavSatFix`
- `/vel` -> `geometry_msgs/msg/TwistStamped`
- `/time_reference` -> `sensor_msgs/msg/TimeReference`

## Estructura del paquete

- `gps_nmea_navsat_ros2/gps_lib/`: parser NMEA, checksum y lógica del driver
- `gps_nmea_navsat_ros2/nodes/`: nodo ROS 2
- `gps_nmea_navsat_ros2/scripts/`: utilidades Python para pruebas y visualización
- `config/params.yaml`: parámetros por defecto
- `launch/nmea_serial.launch.py`: launch file del nodo

## Dependencias útiles

Todas las dependencias declaradas en `package.xml` se instalan con rosdep desde la raíz del
workspace:

```bash
rosdep install --from-paths src --ignore-src -y
```

El visor con mapa también necesita `python3-pil.imagetk`, que rosdep no cubre:

```bash
sudo apt install python3-pil.imagetk
```

O, si prefieres instalarlas a mano con apt, para el nodo ROS 2:

```bash
sudo apt install ros-$ROS_DISTRO-rclpy ros-$ROS_DISTRO-geometry-msgs ros-$ROS_DISTRO-sensor-msgs python3-serial
```

Para los scripts de visualización:

```bash
sudo apt install python3-serial python3-requests python3-pil python3-pil.imagetk python3-tk socat
```

## Build con colcon

Desde la raíz del workspace:

```bash
cd /home/utec/tesis_ws
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --packages-select gps_nmea_navsat_ros2
source install/setup.bash
```

## Ejecutar el nodo ROS 2

### 1. Ejecutar con `ros2 run`

```bash
cd /home/utec/tesis_ws
source /opt/ros/$ROS_DISTRO/setup.bash
source install/setup.bash
ros2 run gps_nmea_navsat_ros2 nmea_serial_node
```

### 2. Ejecutar con parámetros por consola

```bash
cd /home/utec/tesis_ws
source /opt/ros/$ROS_DISTRO/setup.bash
source install/setup.bash
ros2 run gps_nmea_navsat_ros2 nmea_serial_node --ros-args -p port:=/dev/ttyUSB0 -p baud:=4800 -p frame_id:=gps -p use_rmc:=false
```

### 3. Ejecutar con launch file

```bash
cd /home/utec/tesis_ws
source /opt/ros/$ROS_DISTRO/setup.bash
source install/setup.bash
ros2 launch gps_nmea_navsat_ros2 nmea_serial.launch.py
```

### 4. Ejecutar con launch file y archivo de parámetros

```bash
cd /home/utec/tesis_ws
source /opt/ros/$ROS_DISTRO/setup.bash
source install/setup.bash
ros2 launch gps_nmea_navsat_ros2 nmea_serial.launch.py params_file:=/home/utec/tesis_ws/src/gps_nmea_navsat_ros2/config/params.yaml
```

## Parámetros del nodo

Parámetros disponibles en `config/params.yaml`:

- `port`: puerto serial del GPS, por ejemplo `/dev/ttyUSB0`
- `baud`: baudrate del GPS
- `frame_id`: frame del sensor
- `time_ref_source`: nombre de la fuente de tiempo
- `use_rmc`: si es `true`, usa sentencias `RMC` para fix y velocidad

## Scripts Python del paquete

Estos scripts se ejecutan con `python3`, no con `ros2 run`.

### 1. Generador de GPS falso

Archivo:

`gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/fake_gps.py`

Ejemplo:

```bash
python3 /home/utec/tesis_ws/src/gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/fake_gps.py --count 5
```

Enviar datos a un pseudo-serial:

```bash
python3 /home/utec/tesis_ws/src/gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/fake_gps.py --port /tmp/gps_fake_out
```

### 2. Visor simple de datos GPS

Archivo:

`gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/gps_viewer.py`

Ejemplo:

```bash
python3 /home/utec/tesis_ws/src/gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/gps_viewer.py
```

Con autoconexión:

```bash
python3 /home/utec/tesis_ws/src/gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/gps_viewer.py --port /tmp/gps_viewer_in --autoconnect
```

### 3. Visor con mapa OSM en vivo

Archivo:

`gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/gps_map_viewer.py`

Ejemplo:

```bash
python3 /home/utec/tesis_ws/src/gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/gps_map_viewer.py
```

Con autoconexión:

```bash
python3 /home/utec/tesis_ws/src/gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/gps_map_viewer.py --port /tmp/gps_viewer_in --autoconnect
```

## Prueba sin GPS real

### 1. Crear puertos seriales virtuales

```bash
socat -d -d \
  pty,raw,echo=0,link=/tmp/gps_viewer_in \
  pty,raw,echo=0,link=/tmp/gps_fake_out
```

`socat` debe quedar corriendo en esa terminal: los enlaces `/tmp/gps_viewer_in` y
`/tmp/gps_fake_out` solo existen mientras está abierto. Si lo cierras, `fake_gps.py`
falla con `No such file or directory`.

**Alternativa sin socat:** `fake_gps.py` puede crear el puerto virtual por sí mismo.
En ese caso omite este paso y el 2, y ejecuta:

```bash
python3 /home/utec/tesis_ws/src/gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/fake_gps.py --virtual /tmp/gps_viewer_in
```

Déjalo corriendo y continúa en el paso 3 (el visor o el nodo abren `/tmp/gps_viewer_in`).

### 2. Enviar sentencias NMEA falsas

```bash
python3 /home/utec/tesis_ws/src/gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/fake_gps.py --port /tmp/gps_fake_out
```

### 3. Ver datos en la interfaz

```bash
python3 /home/utec/tesis_ws/src/gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/gps_viewer.py --port /tmp/gps_viewer_in --autoconnect
```

O con mapa:

```bash
python3 /home/utec/tesis_ws/src/gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/gps_map_viewer.py --port /tmp/gps_viewer_in --autoconnect
```

### 4. Probar también el nodo ROS 2 con serial virtual

```bash
cd /home/utec/tesis_ws
source /opt/ros/$ROS_DISTRO/setup.bash
source install/setup.bash
ros2 run gps_nmea_navsat_ros2 nmea_serial_node --ros-args -p port:=/tmp/gps_viewer_in
```

Luego puedes verificar:

```bash
ros2 topic echo /fix
ros2 topic echo /vel
ros2 topic echo /time_reference
```

## Tests

Desde la carpeta del paquete:

```bash
cd /home/utec/tesis_ws/src/gps_nmea_navsat_ros2
python3 -m pytest -q test/test_parser.py test/test_driver_core.py test/test_gps_map_viewer.py
```

## Notas

- `fake_gps.py` usa por defecto la ubicación de `Jirón Medrano Silva 165, Barranco 15063 - UTEC Universidad de Ingeniería y Tecnología`.
- `gps_map_viewer.py` descarga mapas de OpenStreetMap y usa caché local en `~/.cache/gps_nmea_navsat_ros2/osm_tiles/`.
- Los visores son solo de lectura: no envían comandos al GPS.
