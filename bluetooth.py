import serial
import time

# Substitua 'COM10' pela porta COM virtual gerada pelo Bluetooth
PORTA_BLUETOOTH = 'COM10'
BAUD_RATE = 9600

try:
    bluetooth = serial.Serial(PORTA_BLUETOOTH, BAUD_RATE, timeout=2)
    print(f"Conectado ao Bluetooth na porta {PORTA_BLUETOOTH}!")
    
    # Abre arquivo CSV para salvar as medições dos 8 canais
    with open("medicoes_sensores.csv", "w") as file:
        file.write("CH0,CH1,CH2,CH3,CH4,CH5,CH6,CH7\n") # Cabeçalho
        
        while True:
            if bluetooth.in_waiting > 0:
                linha = bluetooth.readline().decode('utf-8').strip()
                print("Recebido:", linha)
                
                # Se os dados vierem separados por vírgula
                if "," in linha:
                    file.write(linha + "\n")
                    file.flush() # Força a gravação no disco

except serial.SerialException:
    print("Erro ao conectar à porta COM do Bluetooth.")
except KeyboardInterrupt:
    print("Programa encerrado.")