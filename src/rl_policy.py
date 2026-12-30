import time
import mujoco.viewer
import mujoco
import numpy as np
import glfw 
import torch

modelPath = "/home/victorrocha/Documentos/Programas/Mujoco/models/robots/go2w/warehouse.xml"
policyPath = "/home/victorrocha/Documentos/Programas/Mujoco/models/policies/go2w/policy.pt"
model = mujoco.MjModel.from_xml_path(modelPath)
data = mujoco.MjData(model)
policy = torch.jit.load(policyPath, map_location="cpu").eval()

juntas = model.actuator_trnid[:, 0]
iq = model.jnt_qposadr[juntas]
iv = model.jnt_dofadr[juntas]

q_padrao = np.array([0, 0.5, -1.5] * 2 + [0 ,0.8, -1.5] * 2 + [0] * 4, dtype=float)
escala = np.array([0.125, 0.25, 0.25] * 4 + [5.0] * 4)
kp = np.array([20.0]* 12 + [0] * 4)
kd = np.full(16, 0.5)

def obs(comando, acao):
    R = data.body("base_link").xmat.reshape(3,3)
    gravidade = R.T @ np.array([0, 0, -1.0])
    pos = data.qpos[iq] - q_padrao
    pos[12:] = 0

    return np.concatenate([
        data.sensor("imu_gyro").data * 0.25,
        gravidade,
        comando,
        pos,
        data.qvel[iv] * 0.05,
        acao,
    ])

def inferir(obs):
    entrada = torch.tensor(obs, dtype=torch.float32).unsqueeze(0)
    with torch.no_grad():
        saida = policy(entrada)[0].numpy().astype(float)
    return np.clip(saida, -100, 100)

def torque(acao):
    alvo = acao * escala
    alvo_pos = q_padrao + alvo
    alvo_vel = np.zeros(16)
    alvo_vel[12:] = alvo[12:]
    tau = kp * (alvo_pos - data.qpos[iq]) + kd * (alvo_vel - data.qvel[iv])
    return np.clip(tau, -23.5, 23.5)

def tecla(codigo):
    if codigo == glfw.KEY_UP:
        comando[0] += 0.25      # frente
    elif codigo == glfw.KEY_DOWN:
        comando[0] -= 0.25      # ré
    elif codigo == glfw.KEY_LEFT:
        comando[2] += 0.25      # gira para a esquerda
    elif codigo == glfw.KEY_RIGHT:
        comando[2] -= 0.25      # gira para a direita
    elif codigo == glfw.KEY_A:
        comando[1] += 0.25      # lateral esquerda
    elif codigo == glfw.KEY_D:
        comando[1] -= 0.25      # lateral direita
    elif codigo == glfw.KEY_ENTER:
        comando[:] = 0          # para

    comando[:] = np.clip(comando, -1.0, 1.0)
    print("comando:", comando)

data.qpos[2] = 0.5
data.qpos[iq] = q_padrao
mujoco.mj_forward(model, data)

comando = np.array([0.0, 0.0, 0.0]) #FRENTE/TRAS, esq/dir, gira
acao = np.zeros(16)
passos = round(0.02 / model.opt.timestep)

esq = np.array([])

with mujoco.viewer.launch_passive(model, data, key_callback=tecla) as viewer:

    viewer.cam.type=mujoco.mjtCamera.mjCAMERA_FIXED
    viewer.cam.fixedcamid = model.camera("seguir").id

    while viewer.is_running():
        inicio = time.time()

        acao = inferir(obs(comando, acao))
        for _ in range(passos):
            data.ctrl[:] = torque(acao)
            mujoco.mj_step(model, data)

        viewer.sync()
        time.sleep(max(0, 0.02 - (time.time() - inicio)))