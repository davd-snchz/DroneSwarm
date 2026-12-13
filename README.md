# DroneSwarm

![Simulación de un enjambre de drones distribuido con ROS 2 y RViz2: 30 drones reproduciendo una mano](docs/img/portada.png)

Enjambre de drones simulados sobre ROS 2 que, sin coordinador central, replica en tiempo real la forma de una mano. Cada dron es un proceso independiente que solo conoce la mano objetivo y el estado que publican sus vecinos, y se mueve por descenso de gradiente sobre una teselación de Voronoi centroidal (CVT) hasta que el enjambre cubre la mano de forma uniforme. Si un dron cae, los demás se reparten su hueco; si llega uno nuevo, el enjambre le hace sitio.

El proyecto tiene dos ramas que resuelven la red de forma distinta, con el mismo código de drones y cliente:

- **`main`** (esta): DDS (Fast DDS, el RMW por defecto de ROS 2) sobre un overlay VXLAN de capa 2 montado encima de Tailscale, para que el descubrimiento multicast de DDS llegue del cliente a las máquinas virtuales del servidor.
- **`zenoh-version`**: `rmw_zenoh_cpp` con un router en cada extremo, unidos por TCP sobre Tailscale, sin overlay. La comparación está en `docs/adr/0002-zenoh-con-routers-sobre-tailscale.md` de esa rama.

## Índice

- [Cómo funciona](#cómo-funciona)
- [Arquitectura](#arquitectura)
- [Estructura del repositorio](#estructura-del-repositorio)
- [Requisitos e instalación](#requisitos-e-instalación)
- [Probar todo en una sola máquina](#probar-todo-en-una-sola-máquina)
- [Comandos](#comandos)
- [Parámetros](#parámetros)
- [Despliegue distribuido](#despliegue-distribuido)
- [Comportamiento ante fallos](#comportamiento-ante-fallos)
- [Tests](#tests)
- [Solución de problemas](#solución-de-problemas)
- [Documentación](#documentación)
- [Licencia](#licencia)

## Cómo funciona

1. **La mano.** El cliente publica los 21 landmarks de una mano (la topología de MediaPipe), ya convertidos a metros en el frame `map`. Hoy la mano la genera la mano falsa (`fake_hand`): estática o abriendo y cerrando el puño en bucle. El nodo de visión con cámara (OpenCV + MediaPipe) está previsto pero no implementado.
2. **El dominio.** Por la red solo viajan esos 21 puntos. Cada dron reconstruye por su cuenta el dominio a cubrir, densificando los huesos y la palma en una nube de muestras separadas `sample_spacing` (2 cm). La densificación es determinista: con los mismos landmarks, todos los drones obtienen exactamente el mismo dominio (ADR 0001).
3. **La celda.** Cada dron calcula su celda: las muestras del dominio que tiene más cerca que a cualquier vecino, con la posición de cada vecino proyectada por dead reckoning desde su último estado recibido. Una muestra equidistante de dos drones pertenece al de `drone_id` menor, así que dos drones nunca reclaman el mismo espacio.
4. **El paso.** Cada tick (20 Hz) el dron avanza una fracción `alpha` hacia el centroide de su celda, limitado a `v_max`. Iterado en todos los drones, es el algoritmo de Lloyd: el enjambre converge a una teselación de Voronoi centroidal, que reparte los drones de forma uniforme sobre la mano. Si su celda está vacía, el dron se dirige a la muestra más cercana.
5. **La seguridad.** Antes de aplicarse, cada paso se recorta para que quede dentro de la propia celda de Voronoi del espacio completo, encogida `r_safe / 2` a cada lado de cada bisector. Así dos drones nunca bajan de `r_safe` (0.3 m). Cada vecino aporta el bisector de su última posición recibida y el de su posición proyectada por dead reckoning, y un dron que ya está demasiado cerca de otro solo puede alejarse de él.
6. **El estado.** Cada dron publica en `/swarm/state` su id, un uuid de instancia, su posición y su velocidad. La vista del enjambre, en el cliente, los agrupa en un único `MarkerArray` para RViz2.

Además:

- **Spawn y ruptura de simetría:** sin spawn explícito, cada dron arranca en anillos de 16 posiciones alrededor del origen (radio 5 m, +1,5 m por anillo, a 0,5 m de altura), según su `drone_id`. Al spawn, explícito o no, se le suma un desplazamiento de 5 cm en una dirección derivada del id (espiral áurea), para que dos drones lanzados en el mismo punto se separen.
- **Drones caídos:** un vecino del que no llega estado en `neighbor_timeout` (0.5 s) deja de contar, y los demás se reparten su parte de la mano. Se detecta con un timeout en la aplicación, no con QoS de DDS.
- **Relojes no sincronizados:** el dead reckoning usa el instante de recepción local, nunca el timestamp del emisor.
- **`drone_id` duplicado:** si un dron recibe estado con su mismo id y otro uuid de instancia, termina con un error fatal. Normalmente los dos procesos afectados lo detectan y terminan.
- **Sin mano:** el dron espera quieto en su spawn hasta que llega la primera mano. Si la mano deja de llegar, mantiene la última.

Las fórmulas (descenso de gradiente, CVT, capa de seguridad) y la justificación de la red están en `docs/teoria.md`.

## Arquitectura

```
          Cliente (portátil)                              Servidor (torre)
 ┌──────────────────────────────────┐          ┌──────────────────────────────────┐
 │ fake_hand ──► /hand/landmarks ───┼──────────┼──► drone_<id>  (VM 1)            │
 │                                  │  overlay │    drone_<id>  (VM 1)            │
 │ swarm_view ◄── /swarm/state ◄────┼── VXLAN ─┼─── drone_<id>  (VM 2) ...        │
 │      │                           │ (sobre   │       ▲   │                      │
 │      └─► /swarm/markers ─► RViz2 │ Tailscale│       └───┘ /swarm/state         │
 └──────────────────────────────────┘          └──────────────────────────────────┘
```

- **Cliente:** publica la mano y visualiza el enjambre (mano falsa, vista del enjambre y RViz2).
- **Servidor:** un host con varias máquinas virtuales, cada una con uno o varios drones. Cada dron es un proceso lanzado a mano con su `drone_id`; no hay contenedores, orquestador ni coordinador.

### Topics

| Topic | Tipo | Publica | Contenido | QoS |
|---|---|---|---|---|
| `/hand/landmarks` | `swarm_interfaces/HandLandmarks` | cliente | 21 landmarks en metros, frame `map` | RELIABLE, TRANSIENT_LOCAL, KEEP_LAST(1) |
| `/hand/markers` | `visualization_msgs/MarkerArray` | cliente | la mano objetivo, para RViz2 | por defecto |
| `/swarm/state` | `swarm_interfaces/DroneState` | cada dron | `drone_id`, uuid de instancia, posición, velocidad, timestamp | BEST_EFFORT, KEEP_LAST(10) |
| `/swarm/markers` | `visualization_msgs/MarkerArray` | cliente (vista del enjambre) | el enjambre entero, a ritmo fijo | por defecto |

Como `/hand/landmarks` es TRANSIENT_LOCAL, un dron que arranca tarde recibe la última mano nada más conectarse, siempre que el publicador de la mano siga vivo.

La mano se coloca en el plano YZ del frame `map`: la x de la imagen va al eje Y, la y de la imagen al −Z (hacia arriba) y la profundidad al eje X. RViz2 (con Fixed Frame `map`) muestra `/hand/markers` y `/swarm/markers`; cada dron se dibuja como una esfera de 0,3 m con su id.

## Estructura del repositorio

```
src/
  swarm_interfaces/   mensajes HandLandmarks y DroneState
  swarm_drone/        dron en C++: DroneController (sin ROS) y el nodo drone_<id>
  swarm_client/       cliente en Python: mano falsa, vista del enjambre, conversión de landmarks y config de RViz2
config/
  fastdds_overlay.xml perfil de Fast DDS opcional que restringe DDS al overlay
scripts/
  launch_swarm.sh     lanza N drones en segundo plano
  red-servidor.sh     monta el overlay VXLAN en el host del servidor
  red-cliente.sh      monta el overlay VXLAN en el cliente
docs/
  teoria.md           fundamentos: red, descenso de gradiente, CVT, capa de seguridad
  adr/                decisiones de arquitectura
GLOSSARY.md           vocabulario del proyecto
VIRTUALNETWORK.md     montaje de la red virtual, paso a paso y con detalle
pixi.toml             dependencias y tareas
```

Toda la lógica del dron vive en `DroneController`, una clase C++ sin dependencias de ROS; el nodo ROS es una capa fina que traduce mensajes y temporizadores. Eso permite probar varios drones en un mismo proceso, unidos por un bus falso.

## Requisitos e instalación

- **Linux x86-64.** Es la única plataforma declarada en `pixi.toml`.
- **[pixi](https://pixi.sh)** en cada máquina que ejecute algún proceso. Pixi instala todo lo demás en un entorno aislado desde RoboStack y conda-forge: ROS 2 Lyrical (`ros-lyrical-desktop`, con Fast DDS y RViz2), colcon, CMake, Ninja y los compiladores. No hace falta tener ROS 2 instalado en el sistema.
- **Para el despliegue distribuido**, además: Tailscale en el cliente y en el host del servidor (en el mismo tailnet), `iproute2` y permisos de root para montar el overlay, y un hipervisor en el servidor (libvirt, VirtualBox…) cuyas VMs se puedan conectar a un bridge del host.

En cada máquina:

```bash
git clone https://github.com/davd-snchz/DroneSwarm.git
cd DroneSwarm
pixi run build      # instala el entorno la primera vez y compila con colcon
```

Todas las tareas de pixi cargan `install/setup.sh`, así que hay que compilar antes de lanzar nada. Para un shell con el entorno ya activado (y usar `ros2` directamente): `pixi shell`.

## Probar todo en una sola máquina

En una sola máquina DDS se descubre solo: no hace falta overlay ni perfil de Fast DDS. Cada comando en su propia terminal:

```bash
pixi run fake-hand animated     # la mano, abriendo y cerrando el puño
scripts/launch_swarm.sh 5       # drones 0..4 en segundo plano (logs en log/drones/)
pixi run swarm-view             # agrupa el estado de los drones para RViz2
pixi run rviz                   # en Arch y similares: pixi run rviz-arch
```

En RViz2 se ve la mano objetivo y los drones convergiendo sobre ella. Con muchos drones conviene agrandar la mano, porque dos drones nunca se acercan a menos de `r_safe`: por ejemplo `pixi run fake-hand animated "-p scale:=10.0 -p height:=5.0"` para 40 drones (al agrandar la mano hay que subirla, o la muñeca queda bajo el suelo), que es lo que lanza `launch_swarm.sh` sin argumentos (con la escala por defecto no caben).

## Comandos

### Tareas de pixi

| Comando | Qué hace |
|---|---|
| `pixi run build` | Compila el workspace con `colcon build --symlink-install`. |
| `pixi run test` | Compila y ejecuta los tests (gtest del dron, pytest del cliente). |
| `pixi run drone <id> ["<params>"]` | Lanza el dron `<id>` (nodo `drone_<id>`). `<params>` son parámetros ROS extra, p. ej. `"-p spawn_x:=1.0 -p spawn_y:=0.0 -p spawn_z:=1.0"`. |
| `pixi run fake-hand [static\|animated] ["<params>"]` | Publica la mano falsa, estática (por defecto) o animada. |
| `pixi run swarm-view ["<params>"]` | Lanza la vista del enjambre, que publica `/swarm/markers`. |
| `pixi run rviz` | Abre RViz2 con la configuración del proyecto (`src/swarm_client/config/swarm.rviz`). |
| `pixi run rviz-arch` | Igual, para sistemas con un Mesa más nuevo que el del entorno (p. ej. Arch): fuerza X11 y precarga `/usr/lib/libdrm.so.2` y `/usr/lib/libdrm_amdgpu.so.1` del sistema (pensado para GPUs AMD). |

### Scripts

| Script | Qué hace |
|---|---|
| `scripts/launch_swarm.sh [N] [primer_id]` | Lanza `N` drones (40 por defecto) con ids consecutivos desde `primer_id` (0 por defecto), en segundo plano y con los parámetros por defecto. Deja un log por dron en `log/drones/` (o en `$LOG_DIR`, relativo al directorio actual) y los cierra todos al salir (Ctrl+C incluido). |
| `sudo scripts/red-servidor.sh <ip_tailscale_torre> <ip_tailscale_portatil> [up\|down\|status]` | Monta, desmonta o muestra el overlay VXLAN (VNI 42, UDP 4789) en el host del servidor. `up` espera a que Tailscale esté conectado (no lo levanta) y recrea `vxlan0`; `status` no necesita root. |
| `sudo scripts/red-cliente.sh <ip_tailscale_portatil> <ip_tailscale_torre> [up\|down\|status]` | Lo mismo en el cliente. |

## Parámetros

Se pasan como parámetros ROS en el último argumento de la tarea, entre comillas: `pixi run drone 3 "-p r_safe:=0.4 -p v_max:=1.0"`.

### Dron (`pixi run drone`)

| Parámetro | Por defecto | Descripción |
|---|---|---|
| `drone_id` | — | Identificador del dron, único en todo el enjambre (lo fija el primer argumento de la tarea). |
| `spawn_x`, `spawn_y`, `spawn_z` | derivado del id | Spawn en metros (más el desplazamiento de 5 cm de la ruptura de simetría). Se fijan los tres o ninguno; sin ellos, dos ids distintos nunca comparten spawn. |
| `rate_hz` | 20.0 | Frecuencia del bucle de control y de publicación de estado. |
| `alpha` | 0.5 | Fracción del camino hacia el centroide que se avanza en cada paso. Debe estar en (0, 2). |
| `v_max` | 1.5 | Velocidad máxima, en m/s. |
| `sample_spacing` | 0.02 | Distancia entre muestras al densificar el dominio, en metros. |
| `r_safe` | 0.3 | Separación mínima entre dos drones, en metros. |
| `neighbor_timeout` | 0.5 | Segundos sin estado tras los que un vecino se da por caído. |

### Mano falsa (`pixi run fake-hand`)

| Parámetro | Por defecto | Descripción |
|---|---|---|
| `mode` | `static` | `static` o `animated` (lo fija el primer argumento de la tarea). |
| `period` | 4.0 | Segundos que dura un ciclo de abrir y cerrar el puño, en modo animado. |
| `scale` | 4.0 | Ancho en metros de la imagen de la cámara simulada. La mano ocupa algo más de un tercio de ese ancho y algo más de la mitad del alto: con 4.0 mide unos 1,4 × 2,4 m. |
| `height` | 2.5 | Altura en metros del centro de la imagen. Con los valores por defecto, la muñeca queda a ~1,1 m y las puntas de los dedos a ~3,5 m. |
| `rate_hz` | 10.0 | Frecuencia de publicación. |

### Vista del enjambre (`pixi run swarm-view`)

| Parámetro | Por defecto | Descripción |
|---|---|---|
| `drone_timeout` | 0.5 | Segundos sin estado tras los que un dron deja de dibujarse. |
| `rate_hz` | 30.0 | Frecuencia de publicación de `/swarm/markers`. |

## Despliegue distribuido

El cliente está en una red cualquiera y llega al servidor por internet a través de Tailscale. Tailscale transporta IP unicast pero no el multicast con el que DDS descubre a los demás participantes, así que encima se monta una red de capa 2 con VXLAN: el portátil, el host del servidor y las VMs quedan en la misma LAN virtual, `10.200.0.0/24`, con MTU 1230 (los 1280 de Tailscale menos los 50 de VXLAN).

| Máquina | Interfaz del overlay | IP |
|---|---|---|
| Host del servidor | `br-swarm` (bridge, con `vxlan0` dentro) | 10.200.0.1 |
| Cliente | `vxlan0` | 10.200.0.2 |
| VM 1, VM 2, … | la NIC conectada a `br-swarm` (`ens3`…) | 10.200.0.11, .12, … |

`VIRTUALNETWORK.md` explica el montaje con todo detalle (su §A cubre Tailscale; el camino principal de ese documento usa WireGuard): cortafuegos del bridge, NIC NAT de las VMs, cómo medir el MTU… El resumen:

### 1. Overlay en el host del servidor

Hacen falta las IPs de Tailscale de las dos máquinas (`tailscale ip -4` en cada una).

```bash
sudo scripts/red-servidor.sh <ip_tailscale_torre> <ip_tailscale_portatil>          # up
sudo scripts/red-servidor.sh <ip_tailscale_torre> <ip_tailscale_portatil> status
```

Crea `br-swarm` y el extremo VXLAN hacia el cliente. El bridge tiene que existir antes de arrancar las VMs que lo usan. Los scripts no tocan Tailscale ni el cortafuegos: si UFW está activo y le falta una regla, la escriben en un aviso.

### 2. Cada VM

Una NIC conectada al bridge `br-swarm` (en libvirt, `<interface type='bridge'>` con `<source bridge='br-swarm'/>` y `<mtu size='1230'/>`) y, dentro de la VM:

```bash
sudo ip addr add 10.200.0.11/24 dev ens3   # .12, .13… en las siguientes
sudo ip link set ens3 mtu 1230
sudo ip link set ens3 up
```

### 3. Overlay en el cliente

```bash
sudo scripts/red-cliente.sh <ip_tailscale_portatil> <ip_tailscale_torre>           # up
sudo scripts/red-cliente.sh <ip_tailscale_portatil> <ip_tailscale_torre> status
```

Crea `vxlan0` con la IP 10.200.0.2 y encamina el multicast por él.

Notas:

- Las ACLs del tailnet, si están restringidas, deben permitir UDP 4789 (VXLAN) entre el cliente y el host del servidor.
- Si el host usa `br_netfilter` o Docker, hace falta permitir el reenvío en `br-swarm` (regla FORWARD; ver `VIRTUALNETWORK.md`).
- Si NetworkManager gestiona la NIC del overlay en la VM, hay que excluirla: `sudo nmcli device set ens3 managed no`.
- Ni el overlay ni la IP de las VMs persisten tras reiniciar: hay que volver a ejecutar los scripts y los comandos `ip`.

Para comprobar que el multicast cruza: `pixi run ros2 multicast receive` en una VM y `pixi run ros2 multicast send` en el cliente; la VM debe recibir el mensaje de 10.200.0.2. Para desmontar, la acción `down` de cada script, que nunca tira Tailscale.

### 4. Perfil de Fast DDS (opcional)

DDS anuncia todas las IPs de la máquina. Si una VM conserva su NIC NAT (192.168.122.x en libvirt), el cliente intenta hablar con ella por esa IP, que no alcanza: `ros2 topic list` ve los topics pero `ros2 topic echo` no recibe datos. El perfil `config/fastdds_overlay.xml` restringe el tráfico UDP de DDS a las interfaces del overlay. Se activa en cada terminal, antes de `pixi run …`:

```bash
export FASTDDS_DEFAULT_PROFILES_FILE="$PWD/config/fastdds_overlay.xml"
```

- Nombra `vxlan0`, `br-swarm` y `ens3`; cada máquina usa la que tiene. Si en una VM la NIC del overlay se llama de otra forma (`ip -br addr`, la que tiene la 10.200.0.x), hay que cambiar `ens3` en el XML.
- Solo se activa con el overlay ya levantado. Si Fast DDS escribe `All whitelist interfaces were filtered out`, esa máquina no tiene ninguna de las interfaces del perfil y sus nodos no se comunican con nadie.
- Si las VMs no tienen otra NIC con IP, todo funciona igual sin el perfil.

### 5. Lanzar los procesos

Todas las máquinas con el mismo `ROS_DOMAIN_ID` (o ninguna lo define). Cada proceso en su propia terminal.

En cada VM:

```bash
pixi run drone 3                          # un dron
scripts/launch_swarm.sh 10 100            # drones 100..109 de golpe
```

Varios drones conviven en la misma VM, cada uno con su nodo `drone_<id>`, pero los `drone_id` tienen que ser únicos en todo el enjambre.

En el cliente:

```bash
pixi run fake-hand animated
pixi run swarm-view
pixi run rviz
```

Los drones solo publican su estado: sin la vista del enjambre, RViz2 muestra la mano pero no los drones.

## Comportamiento ante fallos

Se puede comprobar con el enjambre ya formado sobre la mano, en el despliegue distribuido o en una sola máquina. Cada dron suelto, en su propia terminal.

- **Un dron cae.** Lanza `pixi run drone 99`, espera a que se coloque y ciérralo con Ctrl+C. Pasado `neighbor_timeout`, los demás lo dan por caído y se reparten su parte de la mano. Apagar una VM entera tiene el mismo efecto con todos sus drones.
- **Un dron llega tarde.** Lanza `pixi run drone 100`. Recibe la última mano nada más conectarse (si `fake-hand` sigue en marcha), se dirige a ella y el enjambre se reorganiza para hacerle sitio.
- **Dos drones en el mismo punto.** Lanza dos drones con el mismo spawn:

  ```bash
  pixi run drone 200 "-p spawn_x:=0.0 -p spawn_y:=0.0 -p spawn_z:=1.0"
  pixi run drone 201 "-p spawn_x:=0.0 -p spawn_y:=0.0 -p spawn_z:=1.0"
  ```

  La ruptura de simetría los desplaza en direcciones distintas y la capa de seguridad no deja que se acerquen a menos de `r_safe`.
- **Un `drone_id` repetido.** Lanza `pixi run drone 0` con `launch_swarm.sh` en marcha: los dos drones con id 0 terminan con un error fatal.
- **La mano deja de llegar.** Cierra `fake-hand`: los drones mantienen la última mano y siguen en su sitio. Un dron que arranque a partir de entonces se queda quieto en su spawn hasta que vuelva a publicarse una mano.

## Tests

```bash
pixi run test          # gtest del dron y pytest del cliente
```

- **Dron (gtest):** ejercitan `DroneController` con varios drones en el mismo proceso, unidos por un bus falso (`src/swarm_drone/test/fake_bus.hpp`), y comprueban solo comportamiento observable: cobertura, separación mínima, drones caídos, dead reckoning, id duplicado…
- **Cliente (pytest):** conversión de landmarks, pose de la mano falsa y vista del enjambre.

## Solución de problemas

- **RViz2 no arranca o falla al abrir la ventana en Arch y similares:** usa `pixi run rviz-arch`. La tarea precarga `/usr/lib/libdrm.so.2` y `/usr/lib/libdrm_amdgpu.so.1`; con otra GPU o en otra ruta, ajusta `LD_PRELOAD` en `pixi.toml`.
- **RViz2 muestra la mano pero no los drones:** falta `pixi run swarm-view` en el cliente.
- **`ros2 topic list` ve los topics pero no llegan datos:** una máquina anuncia IPs que la otra no alcanza; activa el perfil de Fast DDS (ver [Despliegue distribuido](#4-perfil-de-fast-dds-opcional)).
- **Los drones no se ven entre máquinas:** comprueba el multicast con `ros2 multicast send/receive`, que todas usen el mismo `ROS_DOMAIN_ID` y el estado del overlay con la acción `status` de los scripts.
- **Los drones se amontonan o no caben:** agranda la mano (`scale`) o reduce `r_safe`.
- **Un dron termina nada más arrancar:** otro proceso usa su mismo `drone_id`, o algún parámetro no es válido: falta `drone_id` o es negativo, solo se fijan una o dos coordenadas de spawn, `alpha` fuera de (0, 2), `v_max`, `sample_spacing` o `neighbor_timeout` ≤ 0, o `r_safe` < 0. El mensaje de error lo indica. La mano falsa también falla al arrancar con un `mode` desconocido o `period` ≤ 0.

## Documentación

- `docs/teoria.md`: fundamentos teóricos (descubrimiento RTPS y VXLAN, descenso de gradiente, CVT, capa de seguridad).
- `docs/adr/`: decisiones de arquitectura.
- `GLOSSARY.md`: vocabulario del proyecto.
- `VIRTUALNETWORK.md`: guía detallada de la red virtual.

## Licencia

Apache License 2.0. Ver `LICENSE`.
