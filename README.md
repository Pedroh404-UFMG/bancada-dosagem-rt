# Bancada Didática de Baixo Custo para Armazenagem, Dosagem e Empilhamento de Granulados

![](imagens/foto_bancada_montada.jpg)

Repositório oficial dos códigos-fonte e arquivos de integração do Projeto Final de Curso (PFC) do curso de Engenharia de Controle e Automação da Universidade Federal de Minas Gerais (UFMG).

## 📋 Sobre o Projeto
Este projeto desenvolve e valida experimentalmente uma arquitetura de controle distribuído utilizando um **Soft-PLC** (Raspberry Pi 4 com CODESYS) e uma unidade remota de I/O inteligente (ESP32 com FreeRTOS). O objetivo principal é demonstrar o impacto físico de falhas temporais de preempção do sistema operacional (`PREEMPT_RT` vs. Linux Convencional) sobre um processo de dosagem por perda de peso (*Loss-in-Weight*).

## 📂 Estrutura do Repositório
- `esp32-firmware/`: Código em C++ desenvolvido no Arduino IDE para o ESP32, contendo o tratamento das células de carga (`HX711`), cascata de filtragem digital DSP assimétrica e pilha Modbus RTU/TCP.
- `codesys-plc/`: Algoritmo em Texto Estruturado (ST) da máquina de estados do processo de dosagem, rampa de aceleração (*soft-start*) e compensação adaptativa de material em voo (*Pre-Act*).
- `raspberry-pi-scripts/`: Serviço em Python responsável pelo monitoramento das chaves físicas do painel GPIO e acionamento do teste de estresse do sistema (`stress-ng`).

## 🛠️ Tecnologias e Hardware Utilizados
- **Controlador Mestre:** Raspberry Pi 4 Model B (Quad-Core ARM Cortex-A72)
- **Sistema Operacional / Runtime:** Raspberry Pi OS com *kernel* de tempo real (`PREEMPT_RT`) e CODESYS Control Runtime
- **Unidade Remota:** ESP32 DevKit V1 (Dual-Core Xtensa LX6) rodando FreeRTOS
- **Instrumentação:** Células de carga de 1 kg com módulos condicionadores HX711 (24-bit)
- **Atuadores:** Servomotor (comporta guilhotina), Motor CC da esteira (TT) e Micromotor de giro (N20)
- **Comunicação:** Barramento industrial RS-485 (Modbus RTU) e Rede Wi-Fi (Modbus TCP)

## 🔐 Rede Padrão e Credenciais de Acesso

> **Nota:** Credenciais padrão configuradas exclusivamente para uso didático em rede local isolada no laboratório.

| Serviço / Recurso | Usuário / SSID | Senha | Endereço / Acesso |
| :--- | :--- | :--- | :--- |
| **Wi-Fi Padrão** | `UFMG` | `ufmg_padrao` | WPA2 (2,4 GHz) |
| **SSH (Linux)** | `ufmg` | `UFMGalunos` | `ssh ufmg@bancada-atr.local` |
| **CODESYS Runtime** | `ufmg` | `Alunos26_` | Gateway / Procurar rede (*Scan Network*) |
| **Supervisório (WebVisu)** | — | — | `http://bancada-atr.local:8080/webvisu.htm` |

- **Contingência cabeada:** a interface Ethernet (`eth0`) permanece habilitada via DHCP para acesso direto por cabo caso a rede Wi-Fi não esteja disponível.
- **Descoberta de IP:** se o endereço `.local` (mDNS) não resolver na rede utilizada, execute `ping -4 bancada-atr.local` no computador ou `hostname -I` via SSH no Raspberry Pi e substitua o hostname pelo IPv4 obtido (`http://<IP_DO_PI>:8080/webvisu.htm`).

## 🔗 Conexão entre o ESP32 e o Raspberry Pi

A comunicação entre o Soft-PLC (Raspberry Pi) e a unidade remota (ESP32) opera via **Modbus RTU** (barramento físico RS-485) ou **Modbus TCP** (rede Wi-Fi padrão `UFMG`).

### Configuração via Wi-Fi (Modbus TCP)
1. **Suba a rede padrão:** ative um roteador ou *hotspot* (banda 2,4 GHz, segurança WPA2) com SSID **`UFMG`** e senha **`ufmg_padrao`**.
2. **Inicialize a bancada:** ligue o Raspberry Pi e o ESP32. Ambos conectam-se automaticamente à rede `UFMG`.
   - No Raspberry Pi, aguarde cerca de 20 a 30 segundos após o *boot* até a subida do serviço SSH e da aplicação de arranque (*Boot Application*) do CODESYS em modo **RUN**.
   - No ESP32, certifique-se de que o firmware em `esp32-firmware/` está gravado com o mesmo SSID (`UFMG`) e senha (`ufmg_padrao`).
3. **Verifique o IP do ESP32 no CODESYS:**
   - Como a rede opera em DHCP, o IP atribuído ao ESP32 pode variar conforme o roteador ou *hotspot* utilizado.
   - Consulte o IP atual do ESP32 pelo Monitor Serial ou pela lista de dispositivos conectados no roteador/*hotspot*.
   - Na CODESYS IDE, abra as configurações do dispositivo **Modbus TCP Slave** associado ao ESP32 e atualize o endereço IP caso tenha mudado.
   - Após qualquer alteração, conecte-se (**Online → Logon**), grave a mudança de forma persistente em **Online → Criar aplicação de arranque** e encerre com **Online → Logout**.

## 💾 Backup Completo do Projeto (CODESYS)

O backup completo do projeto (incluindo lógica `PLC_PRG`, telas `WebVisu`, bibliotecas referenciadas e descrições de dispositivo) está disponível no formato `.projectarchive` na aba **Releases** deste repositório.

1. Baixe o arquivo `.projectarchive` na seção **Releases** (coluna lateral direita do repositório).
2. Na CODESYS IDE, acesse **Arquivo → Arquivar projeto → Extrair arquivo...** e selecione o arquivo baixado.
3. Em **Device → Configurações de Comunicação → Procurar rede**, selecione o `bancada-atr` e faça **Online → Logon** com as credenciais do CODESYS (`ufmg` / `Alunos26_`).
4. Coloque a aplicação em execução (`F5`) e execute **Online → Criar aplicação de arranque** para garantir que o programa inicie automaticamente após reinicializações.

## 👤 Autor
- **Pedro Henrique Silva Lima**
- **Orientador:** Prof. Dr. Leandro Freitas de Abreu
- **Instituição:** Universidade Federal de Minas Gerais (UFMG) - Departamento de Engenharia Elétrica (DELT)
