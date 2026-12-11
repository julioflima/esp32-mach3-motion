# ESP32 Motion para Mach3

**Controle de 1 a 6 motores de passo pelo Mach3 usando um ESP32 barato como placa de movimento USB.**

## ⬇️ Downloads (sempre a versão mais recente)
- **Plugin Mach3:** [Esp32Motion.dll](https://github.com/julioflima/esp32-mach3-motion/releases/download/latest/Esp32Motion.dll) → copie para `C:\Mach3\PlugIns\`
- **Firmware ESP32 (completo, gravar em 0x0):** [Esp32Motion-firmware-completo.bin](https://github.com/julioflima/esp32-mach3-motion/releases/download/latest/Esp32Motion-firmware-completo.bin)
- Versões fixas (v0.3.0, …): [Releases](https://github.com/julioflima/esp32-mach3-motion/releases) · o que mudou: [CHANGELOG](CHANGELOG.md)
- Os links acima apontam para o build mais recente da `main` (tag `latest`, atualizada a cada commit).

Este projeto substitui as placas "Mach3 USB Interface" (as que usam o plugin `RnRMotion.dll`, que aparecem no Mach3 como *RnRMotionControllerECO-V2.0*) por um **ESP32 DevKit** comum, com **código aberto** dos dois lados: o plugin do Mach3 e o firmware do ESP32.

O ESP32 tem só as saídas que interessam: **STEP** e **DIR** para cada um dos dois motores (e um ENABLE opcional).

---

## A ideia

O Mach3 foi feito para gerar pulsos pela porta paralela do PC. Como os PCs modernos não têm mais porta paralela (e o Windows não garante tempo real), surgiram as placas de **movimento externo**: o Mach3 calcula a trajetória e um plugin entrega essa trajetória a uma placa, que gera os pulsos com temporização de hardware.

O `RnRMotion.dll` faz exatamente isso, mas com um protocolo USB fechado, que só funciona com a placa dele. Aqui fazemos a mesma coisa com um protocolo aberto e um ESP32:

```
┌──────────────── PC (Windows) ────────────────┐        ┌────────── ESP32 ──────────┐
│                                              │        │                           │
│  Mach3 ──► planejador de trajetória          │        │  buffer de 1024 fatias    │
│              │  (modo externo EX_VMS:        │  USB   │          │                │
│              │   "passos por fatia de 4 ms") │ serial │  timer 100 kHz (DDA)      │
│              ▼                               │ 921600 │          │                │
│  Esp32Motion.dll ──► fatias {dX, dY} ────────┼───────►│  STEP/DIR motor X ──► driver
│        ▲                                     │        │  STEP/DIR motor Y ──► driver
│        └──── posição real / status ◄─────────┼────────│                           │
└──────────────────────────────────────────────┘        └───────────────────────────┘
```

1. **Mach3** interpreta o G-code e, no modo de movimento externo `EX_VMS`, divide o caminho em **fatias de 4 ms**, dizendo quantos passos cada eixo deve dar em cada fatia (já com aceleração, desaceleração e velocidade do *Motor Tuning*).
2. O **plugin** (`Esp32Motion.dll`) lê essas fatias, arredonda para passos inteiros (guardando a fração para não perder precisão) e manda ao ESP32 em pacotes com CRC. Ele também faz o **jog** e a referência dos eixos.
3. O **ESP32** guarda as fatias num buffer e, numa interrupção de 100 kHz, distribui os passos de cada fatia de forma uniforme (algoritmo DDA/Bresenham), gerando pulsos limpos de STEP/DIR.
4. O ESP32 devolve a **posição real** e o espaço livre no buffer; o plugin usa isso para controle de fluxo e para atualizar os **DROs** do Mach3.

### Por que fatias de tempo?
É o mesmo modelo que o Mach3 usava na porta paralela, só que "empacotado": toda a matemática de trajetória continua no Mach3 (que já faz isso muito bem), e o ESP32 só precisa ser pontual. Isso deixa o firmware pequeno, previsível e fácil de auditar.

### Jog com vários eixos ao mesmo tempo
O Mach3 avisa o plugin de cada seta separadamente (`JogOn` ao apertar, `JogOff` ao soltar). O plugin trata **cada motor de forma independente**:
- seta para cima → liga o motor do Y; com ela apertada, seta para a direita → liga também o X (movimento na diagonal);
- soltar uma seta desacelera **só** aquele motor; o outro continua;
- inverter o sentido com o motor andando faz ele desacelerar até parar e voltar no outro sentido;
- cada motor tem sua própria rampa (velocidade e aceleração do *Motor Tuning*, % de jog e Shift = velocidade máxima).

As chamadas do Mach3 chegam uma de cada vez, mas como cada motor só "liga" ou "desliga" o seu próprio perfil, o resultado é o movimento simultâneo.

### Segurança
- **E-stop** no Mach3 → o plugin manda parar na hora e o ESP32 limpa o buffer.
- **Watchdog no ESP32 (dentro da interrupção):** 150 ms sem nenhum pacote válido do PC → E-stop. Funciona mesmo que o programa principal do ESP32 trave.
- **Confirmação (ack) de cada pacote:** todo pacote de movimento é numerado. Se faltar um no ESP32 → E-stop; se o PC não receber a confirmação em 150 ms → E-stop no Mach3.
- **Sem bordas depois da falha:** em E-stop nenhum pulso novo começa e o DIR não muda; um pulso que já tinha começado apenas termina (volta ao repouso), sem passo extra. O ENABLE é desligado na própria interrupção.
- **Troca de nível segura:** inversão de STEP/DIR/ENABLE só é aplicada com os motores desabilitados, para a mudança de nível nunca virar um passo no driver.
- O E-stop fica **travado** até apertar RESET no Mach3.
- O plugin mantém no máximo **0,5 s** de movimento "à frente" (0,2 s no jog), então um Stop/Reset tem latência curta.

---

## Especificações

| Item | Valor |
|---|---|
| Motores | 1 a 6 (`NUM_MOTORS` no firmware e `Motores=` no .ini; padrão 2 = X e Y) |
| Saídas | STEP + DIR por motor, ENABLE opcional |
| Frequência máxima de passos | ~45 kHz por motor (limite configurado no Mach3) |
| Largura do pulso de STEP | 10 µs |
| Setup de DIR antes do STEP | ≥ 10 µs |
| Ligação | USB (serial 921600 baud) |
| Fatia de tempo | 4 ms |
| Placa | ESP32 DevKit (ESP32-WROOM-32) |
| Mach3 | R3.043 (32 bits) |

---

## Estrutura do repositório

| Pasta | Conteúdo |
|---|---|
| `common/` | Protocolo serial (`esp_proto.h`) e gerador de pulsos (`motion_core.h`), compartilhados entre plugin, firmware e testes |
| `firmware/Esp32Motion/` | Programa do ESP32 (Arduino IDE) |
| `plugin/` | Plugin do Mach3 (DLL Windows 32 bits, C++) |
| `tools/` | Ferramenta para testar o ESP32 sem o Mach3 |
| `tests/` | Testes automáticos do gerador de pulsos e do protocolo |
| `.github/workflows/` | Compila a DLL automaticamente no GitHub (veja *Releases/Actions*) |

---

## Ligações do ESP32

| Sinal | GPIO |
|---|---|
| Motor X — STEP | 25 |
| Motor X — DIR | 26 |
| Motor Y — STEP | 18 |
| Motor Y — DIR | 19 |
| ENABLE (opcional, ativo em nível baixo) | 23 |
| LED de status (aceso = habilitado, piscando = E-stop) | 2 |

Ligue o **GND do ESP32** ao GND/COM dos drivers. O ESP32 trabalha com **3,3 V**: a maioria dos drivers com entrada optoacoplada (TB6600, DM542 etc.) funciona ligando STEP+/DIR+ a 3,3 V e STEP−/DIR− aos GPIOs (ou ao contrário, conforme o driver). Se o driver exigir 5 V, use um buffer tipo 74HCT245.

---

## Como usar

### 1. Gravar o ESP32
1. Instale a Arduino IDE e o pacote de placas **esp32** (versão 3.x ou mais nova; testado na 4.0.0).
2. Abra `firmware/Esp32Motion/Esp32Motion.ino`.
3. Placa: **ESP32 Dev Module**. Grave.

### 2. Instalar o plugin
1. Baixe `Esp32Motion.dll` em **Actions** (último build verde → *Artifacts*) ou em **Releases**.
2. Copie para `C:\Mach3\PlugIns\`.
3. Ligue o ESP32 na USB e abra o Mach3. Escolha **ESP32-Motion** na janela "Motion Control Hardware PlugIn sensed".
4. **Pronto — a porta COM é detectada sozinha.** O plugin testa as portas COM em segundo plano, manda um "olá" e fica com a que responder como ESP32 (mensagem *"ESP32 conectado em COMx"* e LED do ESP32 aceso). Aperte **RESET** no Mach3 para habilitar os motores.
   - Na primeira execução é criado `C:\Mach3\PlugIns\Esp32Motion.ini`:
     ```ini
     [ESP32]
     Idioma=EN         ; EN (padrão) ou PT - idioma das mensagens no Mach3
     Porta=AUTO        ; ou fixe uma porta, ex.: COM5
     UltimaPorta=COM5  ; preenchido sozinho; testada primeiro da próxima vez
     Baud=921600
     Motores=2
     EixoMotor1=0      ; 0=X 1=Y 2=Z 3=A 4=B 5=C
     EixoMotor2=1
     EnableInvertido=1
     ```
   - Se o Windows não mostrar uma porta COM para o ESP32, instale o driver do chip USB da placa (CP2102 ou CH340).
   - A detecção manda um pacote curto de 4 bytes em cada porta livre. Se você tiver outro aparelho serial sensível no PC, fixe a porta (`Porta=COM5`) para não testar as outras.
5. Configure **Motor Tuning** (passos por unidade, velocidade, aceleração) como sempre. Inversão de STEP/DIR: *Ports and Pins > Motor Outputs > Low Active*.

### Mensagens no Mach3
Todas as mensagens vêm de um catálogo único (`plugin/Messages.h`), sem acentos, no padrão `ESP32: <o que houve> - <o que fazer>`. Inglês é o padrão; para português use `Idioma=PT` no `.ini` e aperte RESET.

| Situação | EN | PT |
|---|---|---|
| Conectou | `ESP32: connected on COM5 - 2 motors` | `ESP32: conectado em COM5 - 2 motores` |
| Não achou | `ESP32: not found on any COM port - check the USB cable and driver` | `ESP32: nao encontrado em nenhuma porta COM - verifique o cabo USB e o driver` |
| Cabo caiu | `ESP32: no communication - check the USB cable and COM port` | `ESP32: sem comunicacao - verifique o cabo USB e a porta COM` |
| Watchdog | `ESP32: watchdog, PC stopped communicating - press RESET` | `ESP32: watchdog, o PC parou de comunicar - aperte RESET` |

### 3. Testar sem o Mach3
Feche o Mach3 (a porta COM só pode ser usada por um programa de cada vez) e rode:
```bash
pip install pyserial
python tools/esp32_test.py AUTO --steps 3200 -1600            # procura o ESP32 e move motor 1 e 2
python tools/esp32_test.py COM5 --steps 3200 0 800 --speed 4000 --accel 20000
```
A ferramenta faz o mesmo que o plugin (HELLO, CONFIG, ENABLE, fatias de 4 ms com rampa) e no fim confere se a posição informada pelo ESP32 bate com a pedida.

---

## Status

🚧 **Primeira versão, em teste.** O firmware e o protocolo têm testes automáticos; o plugin compila no GitHub Actions, mas ainda precisa ser validado numa máquina real com o Mach3. Abra uma *issue* com o que encontrar.

Ainda não implementado: chaves de home/limite (o ESP32 só tem saídas), sonda, saídas de spindle/coolant.

## Créditos

- Interface de plugin do Mach3: ArtSoft / Newfangled Solutions e o *Mach Plugin Wizard* (Edward D. Bryson).
- Os headers do SDK usados na compilação vêm do projeto aberto **[step2mach](https://github.com/jarekkt/step2mach)** (MIT), que também serviu de referência para o modo `EX_VMS`. Eles são baixados automaticamente no build e não fazem parte deste repositório.
