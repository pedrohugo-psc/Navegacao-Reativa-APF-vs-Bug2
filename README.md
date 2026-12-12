# Avaliação Comparativa entre Campos Potenciais Artificiais e Algoritmo Bug2 com Odometria RK2 em Robô Móvel Diferencial

- **Instituição:** Universidade Federal da Bahia (UFBA) — Escola Politécnica / Programa de Pós-Graduação em Engenharia Elétrica e Computação (PPGEEC)
- **Disciplina:** Robótica Móvel (`PPGEE0060`) — `2026.2`
- **Professor:** Prof. Dr. André Gustavo Scolari Conceição
- **Aluno:** Pedro Hugo Passos da Silva Carlos
- **Projeto:** Etapa I (Odometria RK2) e Etapa II — Tema P6 (Navegação Reativa: APF vs. Bug2)

---

## Resumo

Este repositório apresenta a modelagem, implementação e avaliação experimental de um sistema de localização proprioceptiva e navegação reativa sem mapa global para um robô móvel com acionamento diferencial em **ROS 2 Jazzy Jalisco** e **Gazebo Harmonic**. Na **Etapa I**, implementa-se um estimador de pose plana $(x, y, \theta)$ por integração cinemática diferencial via método de **Runge-Kutta de 2ª ordem (RK2)** a partir dos *encoders* das rodas (`/joint_states`), validado contra o *ground truth* em três trajetórias (linha reta, arco circular e percurso composto em "S"). Na **Etapa II**, avaliam-se comparativamente os métodos clássicos **Campos Potenciais Artificiais (APF)** [1] e **Algoritmo Bug2** [4], operando exclusivamente com odometria estimada (`/odom_est`) e LiDAR 2D (`/scan`), em três cenários sob ruído sensorial controlado ($N = 5$ sementes fixas: `42..46`): Cenário A (obstáculos convexos esparsos e corredor), Cenário B (armadilha côncava em "U") e Cenário GNRON (barreira a $0{,}45\text{ m}$ atrás da meta), além de um estudo paramétrico sobre os ganhos e o raio de influência $\rho_0$ do APF.

---

## Resultados Consolidados

### Etapa I — Validação da Odometria RK2 vs. *Ground Truth*

| Trajetória | Comp. (m) | $\text{RMSE}_p$ (m) | $e_p(t_f)$ (m) | $\text{RMSE}_\theta$ ($^\circ$) | $e_\theta(t_f)$ ($^\circ$) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| Linha Reta (5 m) | 4,99 | 0,0039 | 0,0061 | 0,05 | 0,04 |
| Arco Circular ($R_c = 1\text{ m}$) | 6,26 | 0,0042 | 0,0055 | 0,23 | 0,31 |
| Percurso Composto ("S") | 4,99 | 0,0036 | 0,0039 | 0,17 | 0,04 |

### Etapa II — Comparação APF vs. Bug2 ($N = 5$ execuções, sementes `42..46`, média $\pm$ desvio padrão)

| Cenário | Método | Sucesso (%) | Colisões | $L_{\text{traj}}$ (m) | $T_{\text{tot}}$ (s) | $d_{\min}$ (m) | $\Delta\Theta$ (rad) | Bloqueios (%) | $e_p(t_f)$ (m) | $d_{\text{meta}}$ (m) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Cenário A (Esparsos) | **APF** | 100% | 0 | 10,01 ± 0,00 | 33,4 ± 0,1 | 0,28 ± 0,00 | 12,43 ± 0,06 | 0% | 0,0060 ± 0,0027 | 0,20 ± 0,01 |
| Cenário A (Esparsos) | **Bug2** | 100% | 0 | 9,68 ± 0,02 | 37,2 ± 0,2 | 0,36 ± 0,00 | 11,16 ± 0,18 | 0% | 0,0098 ± 0,0033 | 0,20 ± 0,01 |
| Cenário B (Armadilha "U") | **APF** | 0% | 0 | 3,05 ± 0,00 | 13,2 ± 0,0 | 0,47 ± 0,00 | 5,78 ± 0,11 | 100% | 0,0005 ± 0,0006 | 3,14 ± 0,00 |
| Cenário B (Armadilha "U") | **Bug2** | 100% | 0 | 12,25 ± 0,02 | 45,9 ± 0,1 | 0,38 ± 0,00 | 11,30 ± 0,08 | 0% | 0,0096 ± 0,0022 | 0,20 ± 0,01 |
| Cenário GNRON | **APF** | 0% | 0 | 5,65 ± 0,00 | 22,6 ± 0,0 | 0,80 ± 0,00 | 0,22 ± 0,01 | 100% | 0,0018 ± 0,0012 | 0,35 ± 0,00 |
| Cenário GNRON | **Bug2** | 100% | 0 | 5,81 ± 0,00 | 17,2 ± 0,0 | 0,66 ± 0,00 | 0,00 ± 0,00 | 0% | 0,0039 ± 0,0007 | 0,19 ± 0,00 |

---

## Estrutura do Repositório

```text
Projeto6_PedroHugo/
├── README.md
├── .gitignore
├── Artigo_Navegacao_Reativa_APF_vs_Bug2/
│   └── Artigo_Navegacao_Reativa_APF_vs_Bug2.pdf    # Artigo científico completo (IEEEtran, 8 páginas)
├── Slides_Navegacao_Reativa_APF_vs_Bug2/
│   └── Slides_Navegacao_Reativa_APF_vs_Bug2.pdf    # Apresentação oral em PDF (16 slides)
├── ros2_ws/
│   └── src/projeto6_navegacao/
│       ├── config/bridge_params.yaml       # Ponte ros_gz_bridge (/clock, /cmd_vel, /joint_states, /scan, /ground_truth/odom)
│       ├── models/robo_diferencial/        # Modelo SDF do robô diferencial (R = 0,05 m, L = 0,35 m)
│       ├── worlds/
│       │   ├── mundo_etapa1_vazio.sdf      # Arena livre (Etapa I)
│       │   ├── cenario_a_esparsos.sdf      # Cenário A: obstáculos esparsos e corredor
│       │   ├── cenario_b_armadilha_u.sdf   # Cenário B: armadilha côncava em "U"
│       │   └── cenario_gnron.sdf           # Cenário GNRON: parede a 0,45 m atrás da meta
│       ├── launch/
│       │   ├── simulacao_base.launch.py    # Gazebo Harmonic + ros_gz_bridge
│       │   ├── etapa1_odometria.launch.py  # Execução da Etapa I
│       │   └── etapa2_navegacao.launch.py  # Execução da Etapa II (APF ou Bug2)
│       └── projeto6_navegacao/
│           ├── kinematic_model.py          # Cinemática diferencial e passo RK2
│           ├── odom_estimator_node.py      # Estimador de pose (/joint_states -> /odom_est)
│           ├── etapa1_test_driver.py       # Gerador das trajetórias da Etapa I
│           ├── metrics_logger_node.py      # Avaliador da Etapa I
│           ├── apf_navigator_node.py       # Controlador reativo APF
│           ├── bug2_navigator_node.py      # Controlador reativo Bug2
│           └── nav_metrics_logger_node.py  # Avaliador da Etapa II
├── scripts/
│   ├── run_etapa1.py                       # Bateria automatizada da Etapa I (headless)
│   ├── plot_etapa1.py                      # Figuras e tabela resumo da Etapa I
│   ├── run_etapa2.py                       # Bateria completa da Etapa II (30 + 8 execuções)
│   └── plot_etapa2.py                      # Consolidação de tabelas e figuras da Etapa II
└── resultados/
    ├── etapa1/                             # CSVs e figuras da Etapa I
    ├── etapa2_bateria/                     # 30 execuções (sementes 42..46), tabelas e figuras
    └── etapa2_parametrico/                 # 8 execuções do estudo paramétrico do APF
```

---

## Ambiente e Dependências

- **Sistema Operacional:** Ubuntu Linux 24.04
- **Middleware:** ROS 2 Jazzy Jalisco (`rclpy`, `ros_gz_sim`, `ros_gz_bridge`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `std_msgs`)
- **Simulador:** Gazebo Sim 8.11.0 (Harmonic)
- **Python:** `python3`, `numpy`, `matplotlib`
- **LaTeX (artigo):** `pdflatex`, `bibtex`, `latexmk` (TeX Live)

---

## Como Compilar e Executar

### 1. Compilação do workspace ROS 2
```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
cd ..
```

### 2. Execução interativa no Gazebo (com visualização 3D)
Carregue o ambiente antes de executar os comandos (`source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash`):

```bash
# Etapa I — trajetoria: reta | arco | composto
ros2 launch projeto6_navegacao etapa1_odometria.launch.py trajetoria:=composto

# Etapa II — metodo: apf | bug2 ; cenario: cenario_a | cenario_b | cenario_gnron
ros2 launch projeto6_navegacao etapa2_navegacao.launch.py metodo:=apf cenario:=cenario_a
ros2 launch projeto6_navegacao etapa2_navegacao.launch.py metodo:=bug2 cenario:=cenario_b
ros2 launch projeto6_navegacao etapa2_navegacao.launch.py metodo:=apf cenario:=cenario_gnron
```

### 3. Reprodução automatizada das baterias e gráficos
```bash
# Etapa I (3 trajetórias em modo headless + figuras)
python3 scripts/run_etapa1.py

# Etapa II (30 execuções da bateria principal + 8 paramétricas + tabelas e figuras)
python3 scripts/run_etapa2.py

# Regenerar apenas figuras e tabelas a partir dos dados salvos em resultados/
python3 scripts/plot_etapa1.py
python3 scripts/plot_etapa2.py
```

---

## Referências

- **[1]** O. Khatib, "Real-time obstacle avoidance for manipulators and mobile robots," *The International Journal of Robotics Research*, vol. 5, no. 1, pp. 90–98, 1986.
- **[2]** P. Corke, *Robotics, Vision and Control: Fundamental Algorithms in Python*, 3rd ed. Springer, 2023.
- **[3]** R. Siegwart and I. R. Nourbakhsh, *Introduction to Autonomous Mobile Robots*. Cambridge, MA, USA: MIT Press, 2004.
- **[4]** V. J. Lumelsky and A. A. Stepanov, "Path-planning strategies for a point mobile automaton moving amidst unknown obstacles of arbitrary shape," *Algorithmica*, vol. 2, pp. 403–430, 1987.
- **[5]** S. S. Ge and Y. J. Cui, "New potential functions for mobile robot path planning," *IEEE Transactions on Robotics and Automation*, vol. 16, no. 5, pp. 615–620, Oct. 2000.
- **[6]** Y. Koren and J. Borenstein, "Potential field methods and their inherent limitations for mobile robot navigation," in *Proc. IEEE International Conference on Robotics and Automation (ICRA)*, 1991, pp. 1398–1404.
- **[7]** Open Robotics, "ROS 2 Documentation: Jazzy Jalisco," https://docs.ros.org/en/jazzy/, 2024.
- **[8]** Open Source Robotics Foundation, "Gazebo Harmonic Documentation," https://gazebosim.org/docs/harmonic/, 2024.
