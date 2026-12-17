import math
import time
import serial

# Substitua 'COM10' pela porta COM virtual gerada pelo Bluetooth
PORTA_BLUETOOTH = "COM10"
BAUD_RATE = 9600
ARQUIVO_CSV = "medicoes_sensores.csv"

# Dimensões da matriz de sensores (4 x 5 x 8 = 160 sensores)
NUM_ROWS = 4
NUM_COLS = 5
NUM_CHANNELS = 8

matrix_coords = [(r, c) for r in range(NUM_ROWS) for c in range(NUM_COLS)]
matrix_data = {coord: [None] * NUM_CHANNELS for coord in matrix_coords}

header_cols = [
    f"M({r},{c})_CH{ch}"
    for (r, c) in matrix_coords
    for ch in range(NUM_CHANNELS)
]
header = ",".join(header_cols)

try:
    with serial.Serial(PORTA_BLUETOOTH, BAUD_RATE, timeout=1) as bluetooth:
        time.sleep(0.2)
        bluetooth.reset_input_buffer()
        print(f"Conectado ao Bluetooth na porta {PORTA_BLUETOOTH}!")

        # Modo "w" sobrescreve o arquivo a cada execução (igual ao script original)
        with open(ARQUIVO_CSV, "w", newline="", encoding="utf-8") as file:
            file.write(header + "\n")
            file.flush()

            while True:
                raw = bluetooth.readline()
                if not raw:
                    continue

                linha = raw.decode("utf-8", errors="ignore").strip()
                if not linha:
                    continue

                print("Recebido:", linha)

                parts = [p.strip() for p in linha.split(",")]
                if len(parts) < 11 or parts[0].upper() != "MEDID":
                    continue

                try:
                    row = int(float(parts[1]))
                    col = int(float(parts[2]))
                    values = [float(parts[i]) for i in range(3, 11)]
                except ValueError:
                    continue

                coord = (row, col)
                if coord not in matrix_data or not all(math.isfinite(v) for v in values):
                    continue

                matrix_data[coord] = values

                csv_row = [
                    f"{val:.2f}" if val is not None else ""
                    for rc in matrix_coords
                    for val in matrix_data[rc]
                ]
                file.write(",".join(csv_row) + "\n")
                file.flush()

except serial.SerialException as e:
    print(f"Erro ao conectar à porta COM do Bluetooth: {e}")
except KeyboardInterrupt:
    print("\nPrograma encerrado.")