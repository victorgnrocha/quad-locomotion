# Go2W no MuJoCo

Simulação do Unitree Go2W, um quadrúpede com rodas, dentro de um galpão (warehouse) de demonstração de 30 × 20 m.
Você controla o robô pelo teclado. Uma policy de RL cuida do movimento.

## Instalar

Requer Linux com interface gráfica, Python 3.12+ e 2 GB de RAM livres.

```bash
python3 -m venv .venv
source .venv/bin/activate
mkdir -p ~/.cache/pip-tmp
export TMPDIR=~/.cache/pip-tmp   # evita o erro "Cota da disco excedida"
pip install torch --index-url https://download.pytorch.org/whl/cpu
pip install mujoco
```

## Rodar

```bash
source .venv/bin/activate
python src/rl_policy.py
```

Clique na janela do MuJoCo antes de usar o teclado.

Em notebooks com duas placas, use a NVIDIA:

```bash
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia python src/rl_policy.py
```

## Controlar

| Tecla | Ação |
|---|---|
| `↑` `↓` | Frente e ré |
| `←` `→` | Girar |
| `A` `D` | Andar de lado |
| `Enter` | Parar |
| `[` `]` | Trocar de câmera |
| `Esc` | Câmera livre |

Cada toque muda a velocidade em 0,25, até 1,0 (m/s ou rad/s). O robô mantém o último comando.

## Estrutura

```
src/rl_policy.py         simulação, policy e teclado
models/robots/go2w/      robô e cenas
models/policies/go2w/    rede treinada e configuração
```

| Cena | Ambiente |
|---|---|
| `warehouse.xml` | Galpão demo com estantes e paletes (padrão) |
| `scene.xml` | Degraus |
| `scene_terrain.xml` | Terreno irregular |

Para trocar de cena, mude `modelPath` em `src/rl_policy.py`.

## Como funciona

1. A cada 20 ms, o script lê o robô e monta 57 valores de entrada.
2. A rede devolve 16 ações: posição para as pernas, velocidade para as rodas.
3. Um controle PD converte as ações em torque, a 500 Hz.

## Limites

- O galpão é estático: caixas e paletes têm colisão, mas não se movem.

## Créditos

- **Robô:** [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco), BSD 3-Clause. Câmeras adicionadas aqui.
- **Policy:** [rl_sar](https://github.com/fan-ziqi/rl_sar), Apache 2.0.
- **Configuração de treino:** [robot_lab](https://github.com/fan-ziqi/robot_lab), Apache 2.0.
