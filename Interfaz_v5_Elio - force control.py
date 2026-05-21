# -*- coding: utf-8 -*-
"""
Created on Mon Jun 30 11:07:01 2025

@author: omcan, ecss
"""

import sys
import time
import csv
import os
from datetime import datetime
from collections import deque # Para mantener un tamaño fijo de datos en las gráficas
import numpy as np

# Importar las librerías de Qt
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QLineEdit, QTabWidget, QFormLayout, QMessageBox,
    QStatusBar, QSizePolicy
)
from PyQt5.QtCore import QTimer, QThread, pyqtSignal, Qt, QEventLoop
from PyQt5.QtGui import QDoubleValidator, QIntValidator, QPixmap

# Importar pyqtgraph para las gráficas
import pyqtgraph as pg

# Importar tus módulos de control
from simple_pid import PID
from portCommunication_v9 import initialize_port
from pumpCommands_v9 import send_command_pump, configure_pump, continuous_flow_exp_pump, flow_change_exp
from flowmeterCommands_v9 import create_message

# --- CLASE PARA EL HILO DE ADQUISICIÓN Y CONTROL ---
# Es crucial que la lógica de comunicación serial y control PID corra en un hilo separado
# para no bloquear la interfaz gráfica.

class ControlThread(QThread):
    # Señales para enviar datos a la GUI
    force_data_updated = pyqtSignal(float, float, float) # time_arduino, F_syringe1, F_syringe2
    flow_data_updated = pyqtSignal(float, float) # time_flow_rate, flow_rate
    pid_output_updated = pyqtSignal(float, float) # force_control, flow_control
    experiment_finished = pyqtSignal()
    status_message = pyqtSignal(str) # Para enviar mensajes de estado a la barra de estado de la GUI
    error_occurred = pyqtSignal(str) # Para enviar mensajes de error críticos

    def __init__(self, config):
        super().__init__()
        self.config = config
        self.running = False
        self.pid = None
        self.serialPump = None
        self.serialArduino = None
        self.serialFlowmeter = None

        # Listas para almacenar datos temporalmente antes de escribirlos
        self._values_time_arduino = []
        self._values_F_syringe1 = []
        self._values_F_syringe2 = []
        self._values_time_flow_rate = []
        self._values_flow_rate = []
        self._values_force_control = []
        self._values_flow_control = []
        self._values_setpoint = []

        # --- PID helper state ---
        self.prev_setpoint = None
        self.sp_change_time = None
        self.I_FREEZE_TIME = 1.0   # seconds
        self.pid_enabled = False
        self.hold_pid_until = 0.0

    def run(self):
        self.running = True
        self.status_message.emit("Iniciando experimento...")
        self.experiment_start_time = time.time() # Tiempo de inicio del experimento en este hilo
        self.ratechange = True #Make this false to disactivate the setflow changes in the same experiment

        # Inicializar PID con la configuración actual
        try:
            self.pid = PID(
                self.config['Kp'],
                self.config['Ki'],
                self.config['Kd'],
                setpoint=self.config['SET_FORCE'],
                proportional_on_measurement=False,   # respond to SP changes
                differential_on_measurement=True     # avoid D kick
            )
            self.pid.output_limits = (self.config['MIN_FORCE'], self.config['MAX_FORCE'])
            self.pid.auto_mode = False
            
        except Exception as e:
            self.error_occurred.emit(f"Error al inicializar PID: {e}")
            self.running = False
            return

        # Inicializar puertos serie
        try:
            self.serialPump = initialize_port(self.config['PORT_PUMP'], self.config['BAUDRATE_PUMP'], self.config['TIMEOUT_PUMP'])
            self.serialArduino = initialize_port(self.config['PORT_ARDUINO'], self.config['BAUDRATE_ARDUINO'], self.config['TIMEOUT_ARDUINO'])
            self.serialFlowmeter = initialize_port(self.config['PORT_FLOWMETER'], self.config['BAUDRATE_FLOWMETER'], self.config['TIMEOUT_FLOWMETER'])
            self.status_message.emit("Puertos serie inicializados.")
        except Exception as e:
            self.error_occurred.emit(f"Error al abrir puertos serie: {e}. Verifique la configuración.")
            self.running = False
            self.cleanup_ports()
            return

        # Configurar y arrancar bomba
        try:
            commands_config_default = [
                'DIA 7.500',
                'CLD INF',
                'DIR INF',
                f'RAT {self.config["INITIAL_FLOW"]:.3f} MM',
            ]
            configure_pump(self.serialPump, commands_config_default)
            continuous_flow_exp_pump(self.serialPump)
            self.status_message.emit(f"Bomba configurada y en marcha a {self.config['INITIAL_FLOW']} mL/min.")
        except Exception as e:
            self.error_occurred.emit(f"Error al configurar/iniciar bomba: {e}")
            self.running = False
            self.cleanup_ports()
            return

        # Bucle principal de control y adquisición
        while self.running and (time.time() - self.experiment_start_time) < self.config['TIME_EXPERIMENT']:
            try:
                # --- Lectura de Datos del Arduino (Fuerza) ---
                decoded_data = ""
                while self.running: # Bucle interno para asegurar lectura válida
                    if not self.serialArduino.in_waiting:
                        time.sleep(0.001) # Pequeña pausa para no saturar CPU
                        continue

                    decoded_data = self.serialArduino.readline().decode("utf-8").strip('\r\n')
                    print("RAW:", decoded_data)
                    try:
                        values_Arduino = [float(item) for item in decoded_data.split()]
                        print("values_Arduino:", values_Arduino)
                        if len(values_Arduino) == 3:
                            print("break1")
                            break # Datos válidos
                            print("break2")
                        else:
                            self.status_message.emit(f"WARN: Formato de datos Arduino inválido: '{decoded_data}'")
                    except ValueError:
                        self.status_message.emit(f"WARN: No se pudo convertir datos Arduino a float: '{decoded_data}'")

                if not self.running: break # Si se detuvo durante la lectura interna

                time_arduino_val = values_Arduino[0]
                F_syringe1_val = values_Arduino[2]
                F_syringe2_val = values_Arduino[1]

                self._values_time_arduino.append(time_arduino_val)
                self._values_F_syringe1.append(F_syringe1_val)
                self._values_F_syringe2.append(F_syringe2_val)
                

                # --- Lectura de Datos del Caudalímetro ---
                flow_rate_ml_min_val = 0.0
                while self.running: # Bucle interno para asegurar lectura válida
                    self.serialFlowmeter.write(create_message())
                    response_flow = self.serialFlowmeter.read(12)

                    if len(response_flow) == 12:
                        flow_rate_pl_s = int.from_bytes(response_flow[7:11], byteorder='big')
                        flow_rate_ml_min_val = (flow_rate_pl_s * 60) / 1e9  # Convertir de pL/s a mL/min
                        if 0 <= flow_rate_ml_min_val <= 1: # Rango de validación
                            break
                        """else:
                            self.status_message.emit(f"WARN: Flujo fuera de rango: {flow_rate_ml_min_val:.2f} mL/min, retrying...")"""
                    else:
                        self.status_message.emit(f"WARN: Longitud de respuesta de caudalímetro inválida: {len(response_flow)}, retrying...")
                    time.sleep(0.01) # Pequeña pausa antes de reintentar

                if not self.running: break # Si se detuvo durante la lectura interna

                elapsed_time_flow = time.time() - self.experiment_start_time
                self._values_time_flow_rate.append(elapsed_time_flow)
                self._values_flow_rate.append(flow_rate_ml_min_val)

                self.force_data_updated.emit(elapsed_time_flow, F_syringe1_val, F_syringe2_val)
                self.flow_data_updated.emit(elapsed_time_flow, flow_rate_ml_min_val)

                # --- Aplicar Control PID ---
                """ In the updated control logic, after a 15-second stabilization period, the PID controller is enabled with self.pid.set_auto_mode(True, last_output=0), which synchronizes
                the PID’s internal state with the pump’s current flow. This ensures that the PID does not produce an abrupt jump when it starts. During rate changes, instead of relying solely on the PID
                output (u_pid), a feed-forward term equal to the setpoint (u_ff = self.pid.setpoint) is added. This feed-forward immediately sets the pump flow close to the desired target, while the PID only
                corrects small errors. Without this feed-forward, the PID would attempt to reach the setpoint from the last measured flow (correcting the values from the previous baseline), which can cause temporary
                dips below the target due to measurement noise,
                flow inertia, or delayed response. By combining feed-forward with PID correction (flow_control_val = u_ff + u_pid), the system achieves an immediate jump to the new flow while maintaining smooth
                adjustments, preventing undershoot and improving response time."""

                t_stabilization = time.time() - self.experiment_start_time
                if t_stabilization > 15: # Tiempo de estabilización = 15s for flowramp up and 6 s for pid tuning 
                    
                    if not self.pid_enabled:
                        self.pid_enabled = True
                        self.pid.set_auto_mode(True, last_output=0.0) #last_output=self.config["INITIAL_FLOW"] → Sync the PID internal state with the current output

                    if self.config['Kp'] == 0:
                        flow_control_val = self.config['SET_FLOW']
                    elif self.ratechange:
                        """IMPORTANT: ITS ESSENTIAL TO START THE SET1 AT A FORCE VALUE CORRESPONDING TO THAT OF WHEN THE SENSOR TOUCHES THE SYRINGE INITIALLY or always above that value """
                        flowtime = 5
                        set1 = 1.5
                        set2 = 2
                        set3 = 2.5
                        set4 = 3
                        set5 = 3.5
                        if time.time() - self.experiment_start_time > 15+(flowtime*4):
                            self.config['SET_FORCE'] = set5
                            self.pid.setpoint = set5
                            force_control_val = set5

                        elif time.time() - self.experiment_start_time > 15+(flowtime*3):
                            self.config['SET_FORCE'] = set4
                            self.pid.setpoint = set4
                            force_control_val = set4

                        elif time.time() - self.experiment_start_time > 15+(flowtime*2):
                            self.config['SET_FORCE'] = set3
                            self.pid.setpoint = set3
                            force_control_val = set3

                        elif time.time() - self.experiment_start_time > 15+(flowtime*1):
                            self.config['SET_FORCE'] = set2  
                            self.pid.setpoint = set2  
                            force_control_val = set2

                        elif time.time() - self.experiment_start_time > 15+(flowtime*0):
                            self.config['SET_FORCE'] = set1
                            self.pid.setpoint = set1
                            force_control_val = set1

                        # --- FEED-FORWARD ---
                        #Feed-forward gives instant jump, PID corrects error, Integral doesn’t slow the step
                        u_ff = self.pid.setpoint  # pump flow ≈ desired flow

                        """# --- Hydrogel conditional integration control --------------------------- 
                        error = u_ff - F_syringe1_val
                        threshold = 0.3 * self.pid.setpoint  # 30% error threshold
                        current_kp, current_ki, current_kd = self.pid.tunings

                        if abs(error) > threshold:
                            # STAGE 1: High error / Startup
                            # Use Proportional only to avoid windup
                            if current_ki != 0: # Only update if we aren't already in P-only mode
                                self.pid.tunings = (self.config['Kp'], 0, self.config['Kd'])
                                self.status_message.emit("Control: P-only (Breaking yield stress)")
                        else:
                            # STAGE 2: Near setpoint
                            # Enable Ki to eliminate the offset
                            if current_ki == 0: # Only update if we are transitioning from P-only to PID
                                self.pid.tunings = (self.config['Kp'],self.config['Ki'], self.config['Kd']) # enable integral
                                self.status_message.emit("Control: PI enabled (Settling offset)")
                        # ------------------------------------------------------------------------ """
                        
                        u_pid = self.pid(F_syringe1_val)
                        # --- FINAL COMMAND ---
                        #force_control_val = u_ff + u_pid # Comment this section to deselect the PID system
                        force_control_val = u_pid # Comment this section to deselect the PID system
                        
                    else:
                        # --- FEED-FORWARD ---
                        #Feed-forward gives instant jump, PID corrects error, Integral doesn’t slow the step
                        u_ff = self.pid.setpoint  # pump flow ≈ desired flow

                        """# --- Hydrogel conditional integration control --------------------------- 
                        error = abs(u_ff - F_syringe1_val)
                        threshold = 0.3 * self.pid.setpoint  # 30% error threshold
                        current_kp, current_ki, current_kd = self.pid.tunings

                        if error > threshold:
                            # STAGE 1: High error / Startup
                            # Use Proportional only to avoid windup
                            if current_ki != 0: # Only update if we aren't already in P-only mode
                                self.pid.tunings = (self.config['Kp'], 0, self.config['Kd'])
                                self.status_message.emit("Control: P-only (Breaking yield stress)")
                        else:
                            # STAGE 2: Near setpoint
                            # Enable Ki to eliminate the offset
                            if current_ki == 0: # Only update if we are transitioning from P-only to PID
                                self.pid.tunings = (self.config['Kp'],self.config['Ki'], self.config['Kd']) # enable integral
                                self.status_message.emit("Control: PI enabled (Settling offset)")
                        # ------------------------------------------------------------------------ """

                        u_pid = self.pid(F_syringe1_val)
                        # --- FINAL COMMAND ---
                        #force_control_val = u_ff + u_pid # Comment this section to deselect the PID system
                        force_control_val = u_pid # Comment this section to deselect the PID system: USE THIS FOR PID TUNING 
                       
                    # Asegurarse de que SET_FORCE no sea cero para evitar división por cero
                    if self.config['SET_FORCE'] != 0:
                        #flow_control_val = self.config['INITIAL_FLOW'] * (force_control_val / self.config['SET_FORCE'])
                        flow_control_val = 0.1 * (force_control_val / 3)
                        print('flow control value from pid:', flow_control_val)
                    else:
                        flow_control_val = self.config['INITIAL_FLOW'] # Si la consigna es 0, no escalar el flujo
                        self.status_message.emit("WARN: SET_FORCE es cero. El control de flujo no escalará.")

                    flow_control_val = max(self.config['MIN_FLOW'], min(flow_control_val, self.config['MAX_FLOW'])) # Clamping
                    
                    self._values_setpoint.append(self.pid.setpoint) #Record the value to plot 
                    self._values_force_control.append(force_control_val)
                    self._values_flow_control.append(flow_control_val)
                    self.pid_output_updated.emit(force_control_val, flow_control_val)

                    send_command_pump(self.serialPump, f'RAT {flow_control_val:.3f}')
                else:
                    self._values_setpoint.append(self.pid.setpoint)
                    self._values_force_control.append(0.0)
                    self._values_flow_control.append(self.config['INITIAL_FLOW']) # La bomba sigue en el flujo inicial
                    self.pid_output_updated.emit(0.0, self.config['INITIAL_FLOW'])

                time.sleep(0.05) # Pequeño retardo para controlar la frecuencia de lectura/control

            except Exception as e:
                self.error_occurred.emit(f"Error en bucle de control: {e}")
                self.running = False # Detener el bucle en caso de error crítico

        # --- Move pump backwards and STOP experiment ---
        try:
            send_command_pump(self.serialPump, 'DIR WDR')
            send_command_pump(self.serialPump, 'RAT 1.000') # Move backwards at 1 mL/min
            time.sleep(1) # Move backwards for 1 second
            self.status_message.emit("Pump moved back to relieve force on sensors.")
        except Exception as e:
            self.status_message.emit(f"Error when moving pump backwards post-experiment: {e}")
            
        self.stop() # Asegura que se llama a stop para la limpieza y guardado
        self.experiment_finished.emit() # Señal para indicar que el experimento ha terminado

    def stop(self):
        self.running = False
        self.status_message.emit("Deteniendo experimento...")
        self.cleanup_ports()
        self.save_data()
        self.status_message.emit("Experimento detenido y datos guardados.")

    def cleanup_ports(self):
        # Asegurarse de cerrar todos los puertos y detener la bomba
        if self.serialPump and self.serialPump.is_open:
            try:
                send_command_pump(self.serialPump, 'STP') # Detener la bomba
                time.sleep(0.1) # Pequeña pausa para asegurar el comando
                self.serialPump.close()
                self.status_message.emit("Bomba detenida y puerto cerrado.")
            except Exception as e:
                self.status_message.emit(f"Error al detener bomba o cerrar puerto: {e}")
        if self.serialArduino and self.serialArduino.is_open:
            try:
                self.serialArduino.close()
                self.status_message.emit("Puerto Arduino cerrado.")
            except Exception as e:
                self.status_message.emit(f"Error al cerrar puerto Arduino: {e}")
        if self.serialFlowmeter and self.serialFlowmeter.is_open:
            try:
                self.serialFlowmeter.close()
                self.status_message.emit("Puerto caudalímetro cerrado.")
            except Exception as e:
                self.status_message.emit(f"Error al cerrar puerto caudalímetro: {e}")

    def save_data(self):
        if not self._values_time_arduino:
            self.status_message.emit("No hay datos para guardar.")
            return

        # Crear nombre de archivo y carpeta
        timenow = datetime.now()
        self.timestamp = timenow.strftime("%Y-%m-%d_%H-%M-%S")
        folder_name = f"ForceControl-ForceSet_{self.config['SET_FORCE']}-Kp_{self.config['Kp']}-Ki_{self.config['Ki']}-Kd_{self.config['Kd']}_{self.timestamp}"
        script_directory = os.path.dirname(os.path.abspath(__file__))
        self.folder_path = os.path.join(script_directory, folder_name)
        os.makedirs(self.folder_path, exist_ok=True)

        file_name_csv = f"ForceFlowData_{self.timestamp}.csv"
        file_path = os.path.join(self.folder_path, file_name_csv)

        try:
            with open(file_path, "w", newline='') as f:
                writer = csv.writer(f, delimiter=",")
                writer.writerow([
                    "Time Arduino [s]",
                    "Force Syringe 1 [N]",
                    "Force Syringe 2 [N]",
                    "Program Time Flow [s]", # Tiempo del programa cuando se lee el flowmeter
                    "Measured Flow Rate [mL/min]",
                    "PID Force Control Output [N]",
                    "PID Flow Control Calculated [mL/min]" # Aquí mL/min para la bomba
                ])

                # Asegurar que todas las listas tengan la misma longitud para escritura
                min_len = min(
                    len(self._values_time_arduino),
                    len(self._values_F_syringe1),
                    len(self._values_F_syringe2),
                    len(self._values_time_flow_rate),
                    len(self._values_flow_rate),
                    len(self._values_force_control),
                    len(self._values_flow_control)
                )

                for i in range(min_len):
                    writer.writerow([
                        self._values_time_arduino[i],
                        self._values_F_syringe1[i],
                        self._values_F_syringe2[i],
                        self._values_time_flow_rate[i],
                        self._values_flow_rate[i],
                        self._values_force_control[i],
                        self._values_flow_control[i]
                    ])
            self.status_message.emit(f"Datos guardados en: {file_path}")

            # Generar gráficas PNG
            #self.plot_and_save_data(self.folder_path, self.timestamp) This was moved to the MainWindow to function stop 

        except Exception as e:
            self.error_occurred.emit(f"Error al guardar datos: {e}")


    def plot_and_save_data(self, folder_path, timestamp, _values_time_flow_rate, _values_F_syringe1, _values_F_syringe2, _values_flow_rate, _values_flow_control, _values_setpoint):
        # Plotting with matplotlib (can also be done with pyqtgraph directly if preferred for saved images)
        import matplotlib.pyplot as plt

        # Force vs Time Plot
        fig1, ax1 = plt.subplots(figsize=(10, 6))
        ax1.plot(_values_time_flow_rate[:len(_values_F_syringe1)], _values_F_syringe1,
                 label="Syringe 1 (Measured)", color='black', marker='o', markersize=3, linestyle='-', linewidth=0.5)
        ax1.plot(_values_time_flow_rate[:len(_values_F_syringe2)], _values_F_syringe2,
                 label="Syringe 2 (Measured)", color='blue', marker='o', markersize=3, linestyle='-', linewidth=0.5)

        # Plot Setpoint (if available and not constant for the whole experiment)
        # For a constant setpoint, a horizontal line is better
        #ax1.axhline(self.config['SET_FORCE'], color='red', linestyle='--', label=f"Setpoint ({self.config['SET_FORCE']} N)")
        ax1.plot(_values_time_flow_rate[:len(_values_setpoint)], _values_setpoint, linestyle='--', color='red', label='Setpoint')

        ax1.set_title("Force vs. Time Data")
        ax1.set_xlabel("Time (s)")
        ax1.set_ylabel("Force (N)")
        ax1.legend()
        ax1.grid(True)
        force_file_name_png = f"ForceSensorData_Plot_{timestamp}.png"
        fig1.savefig(os.path.join(folder_path, force_file_name_png), dpi=300)
        plt.close(fig1)

        # Flow Rate vs Time Plot
        fig2, ax2 = plt.subplots(figsize=(10, 6))
        ax2.plot(_values_time_flow_rate[:len(_values_flow_rate)], _values_flow_rate,
                 label="Measured Flow Rate", color='green', marker='x', markersize=3, linestyle='-', linewidth=0.5)
        ax2.plot(_values_time_flow_rate[:len(_values_flow_control)], _values_flow_control,
                 label="Commanded Flow Rate (PID)", color='purple', marker='+', markersize=3, linestyle='-', linewidth=0.5)

        ax2.set_title("Flow Rate vs. Time Data")
        ax2.set_xlabel("Time (s)")
        ax2.set_ylabel("Flow Rate (mL/min)")
        ax2.legend()
        ax2.grid(True)
        flow_file_name_png = f"FlowSensorData_Plot_{timestamp}.png"
        fig2.savefig(os.path.join(folder_path, flow_file_name_png), dpi=300)
        plt.close(fig2)

        self.status_message.emit("Gráficas guardadas.")

        # Limpiar listas después de guardar
        self._values_time_arduino.clear()
        self._values_F_syringe1.clear()
        self._values_F_syringe2.clear()
        self._values_time_flow_rate.clear()
        self._values_flow_rate.clear()
        self._values_force_control.clear()
        self._values_flow_control.clear()

# --- CLASE PRINCIPAL DE LA VENTANA DE LA GUI ---

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Sistema de Control PID de Fuerza y Flujo")
        self.setGeometry(100, 100, 1300, 800) # Tamaño inicial de la ventana

        self.control_thread = None # Hilo para la lógica de control

        # --- Datos para las gráficas (usando deque para limitar la cantidad de puntos) ---
        # Mover estas inicializaciones ANTES de llamar a self.init_ui()
        self.max_points = 500 # Número máximo de puntos a mostrar en las gráficas
        self.time_data = deque(maxlen=self.max_points)
        self.force1_data = deque(maxlen=self.max_points)
        self.force2_data = deque(maxlen=self.max_points)
        self.setpoint_data = deque(maxlen=self.max_points) # Para graficar la consigna
        self.flow_time_data = deque(maxlen=self.max_points)
        self.flow_measured_data = deque(maxlen=self.max_points)
        self.flow_commanded_data = deque(maxlen=self.max_points)

        # --- Valores de configuración por defecto (Global Values) ---
        self.config = {
            # Experiment setup
            'SET_FORCE': 1,
            'INITIAL_FLOW': 0.1,
            'MIN_FLOW': 0.001,
            'MAX_FLOW': 2.5, #max flow was 1.5 for water and glycerol 

            # Define parameters for PID control. Water Kp = 1.5, Ki = 0.6, Kd = 0.01,  Glycerol 88% Kp = 2.0, Ki = 1.5, Kd = 0.01, Hydrogel Kp = 1.25, Ki = 0.05, Kd = 0.05
            'Kp':2,
            'Ki': 1.5,
            'Kd': 0.01,
            'MIN_FORCE': 0.0001,
            'MAX_FORCE': 35,

            'TIME_EXPERIMENT': 215,

            # Define parameters for serial port communication
            'PORT_PUMP': "COM6",
            'PORT_ARDUINO': "COM5",
            'PORT_FLOWMETER': "COM3",

            'BAUDRATE_PUMP': 9600,
            'BAUDRATE_ARDUINO': 9600,
            'BAUDRATE_FLOWMETER': 115200,

            'TIMEOUT_PUMP': 0.1,
            'TIMEOUT_ARDUINO': 1,
            'TIMEOUT_FLOWMETER': 10
        }

        self.init_ui() # Ahora init_ui() se llamará después de que las deques estén inicializadas

        # La barra de estado se inicializa dentro de init_ui()
        # self.main_layout.addWidget(self.tab_widget) # Esta línea es redundante aquí, ya está en init_ui

    def init_ui(self):
        self.central_widget = QWidget()
        self.setCentralWidget(self.central_widget)
        self.main_layout = QVBoxLayout(self.central_widget)

        self.tab_widget = QTabWidget()
        self.main_layout.addWidget(self.tab_widget)

        self.create_main_tab()
        self.create_config_tab()

        self.main_layout.addWidget(self.tab_widget)

        # Barra de estado
        self.statusBar = QStatusBar()
        self.setStatusBar(self.statusBar)
        self.statusBar.showMessage("Listo para iniciar experimento.")

    def create_main_tab(self):
        self.main_tab = QWidget()
        self.tab_widget.addTab(self.main_tab, "Control y Monitorización")
        self.main_tab_layout = QVBoxLayout(self.main_tab)

        # Sección de Controles y Entradas
        controls_layout = QHBoxLayout()
        form_layout = QFormLayout()

        # Botón Calibracion
        self.calibration_button = QPushButton("Calibración de Sistema")
        self.calibration_button.setStyleSheet("background-color: #FFB347;")
        self.calibration_button.clicked.connect(self.system_calibration)
        form_layout.addRow(self.calibration_button)

        # Botón Iniciar/Detener
        self.start_stop_button = QPushButton("Iniciar Experimento")
        self.start_stop_button.setStyleSheet("background-color: lightgreen;")
        self.start_stop_button.clicked.connect(self.toggle_experiment)
        form_layout.addRow(self.start_stop_button)

        # Casillas de entrada
        self.set_force_input = QLineEdit(str(self.config['SET_FORCE']))
        self.set_force_input.setValidator(QDoubleValidator())
        form_layout.addRow("Fuerza Consigna (N):", self.set_force_input)

        self.kp_input = QLineEdit(str(self.config['Kp']))
        self.kp_input.setValidator(QDoubleValidator())
        form_layout.addRow("Kp:", self.kp_input)

        self.ki_input = QLineEdit(str(self.config['Ki']))
        self.ki_input.setValidator(QDoubleValidator())
        form_layout.addRow("Ki:", self.ki_input)

        self.kd_input = QLineEdit(str(self.config['Kd']))
        self.kd_input.setValidator(QDoubleValidator())
        form_layout.addRow("Kd:", self.kd_input)

        self.time_experiment_input = QLineEdit(str(self.config['TIME_EXPERIMENT']))
        self.time_experiment_input.setValidator(QIntValidator())
        form_layout.addRow("Duración Experimento (s):", self.time_experiment_input)

        controls_layout.addLayout(form_layout)
        self.main_tab_layout.addLayout(controls_layout)
        
        # Image in top-right corner
        image_label = QLabel()
        script_dir = os.path.dirname(os.path.abspath(__file__)) # Get the directory where this script is located
        image_path = os.path.join(script_dir, "logo.png") # Build the full path to the image in the same folder
        pixmap = QPixmap(image_path).scaled(850, 850, Qt.KeepAspectRatio, Qt.SmoothTransformation)
        image_label.setPixmap(pixmap)
        image_label.setAlignment(Qt.AlignTop | Qt.AlignRight)
        controls_layout.addStretch(1)  # Push everything to the left
        controls_layout.addWidget(image_label)  # Add it beside the form

        self.main_tab_layout.addLayout(controls_layout)

        # --- Gráficas ---
        graphs_layout = QHBoxLayout()

        # Gráfica de Fuerza
        self.force_plot_widget = pg.PlotWidget()
        self.force_plot_widget.setTitle("Fuerza vs. Tiempo")
        self.force_plot_widget.setLabel('left', "Fuerza (N)", units=None)
        self.force_plot_widget.setLabel('bottom', "Tiempo (s)", units=None)
        self.force_plot_widget.addLegend()
        self.force_plot_widget.showGrid(x=True, y=True)
        self.force1_curve = self.force_plot_widget.plot(self.flow_time_data, self.force1_data, pen=pg.mkPen('b', width=3), name='Syringe 1')
        self.force2_curve = self.force_plot_widget.plot(self.flow_time_data, self.force2_data, pen=pg.mkPen('g', width=3), name='Syringe 2')
        self.setpoint_curve = self.force_plot_widget.plot(self.flow_time_data, self.setpoint_data, pen=pg.mkPen('r', width=2, style=Qt.DotLine), name='Setpoint')
        graphs_layout.addWidget(self.force_plot_widget)

        # Gráfica de Flujo
        self.flow_plot_widget = pg.PlotWidget()
        self.flow_plot_widget.setTitle("Flujo vs. Tiempo")
        self.flow_plot_widget.setLabel('left', "Flujo (mL/min)", units=None)
        self.flow_plot_widget.setLabel('bottom', "Tiempo (s)", units=None)
        self.flow_plot_widget.addLegend()
        self.flow_plot_widget.showGrid(x=True, y=True)
        self.flow_measured_curve = self.flow_plot_widget.plot(self.flow_time_data, self.flow_measured_data, pen=pg.mkPen('c', width=3), name='Medido')
        self.flow_commanded_curve = self.flow_plot_widget.plot(self.flow_time_data, self.flow_commanded_data, pen=pg.mkPen('m', width=3), name='Impuesto (PID)')
        graphs_layout.addWidget(self.flow_plot_widget)

        self.main_tab_layout.addLayout(graphs_layout)
        self.main_tab_layout.setStretch(1, 1) # Asegura que las gráficas ocupen el espacio restante

    def create_config_tab(self):
        self.config_tab = QWidget()
        self.tab_widget.addTab(self.config_tab, "Configuración")
        self.config_tab_layout = QVBoxLayout(self.config_tab)
        form_layout = QFormLayout()

        # Parámetros de Flujo de Bomba
        self.initial_flow_input = QLineEdit(str(self.config['INITIAL_FLOW']))
        self.initial_flow_input.setValidator(QDoubleValidator())
        form_layout.addRow("INITIAL_FLOW (mL/min):", self.initial_flow_input)

        self.min_flow_input = QLineEdit(str(self.config['MIN_FLOW']))
        self.min_flow_input.setValidator(QDoubleValidator())
        form_layout.addRow("MIN_FLOW (mL/min):", self.min_flow_input)

        self.max_flow_input = QLineEdit(str(self.config['MAX_FLOW']))
        self.max_flow_input.setValidator(QDoubleValidator())
        form_layout.addRow("MAX_FLOW (mL/min):", self.max_flow_input)

        # Configuración de Puertos Serie
        self.port_pump_input = QLineEdit(self.config['PORT_PUMP'])
        form_layout.addRow("PORT_PUMP:", self.port_pump_input)

        self.port_arduino_input = QLineEdit(self.config['PORT_ARDUINO'])
        form_layout.addRow("PORT_ARDUINO:", self.port_arduino_input)

        self.port_flowmeter_input = QLineEdit(self.config['PORT_FLOWMETER'])
        form_layout.addRow("PORT_FLOWMETER:", self.port_flowmeter_input)

        self.config_tab_layout.addLayout(form_layout)
        self.config_tab_layout.addStretch(1) # Para que los campos no se expandan

        # Botón para aplicar configuración
        self.apply_config_button = QPushButton("Aplicar Configuración")
        self.apply_config_button.setStyleSheet("background-color: lightgreen;")
        self.apply_config_button.clicked.connect(self.apply_configuration)
        self.config_tab_layout.addWidget(self.apply_config_button)


    def update_graph_data(self, time_val, f1_val, f2_val):
        """Actualiza los datos de la gráfica de fuerza."""
        self.time_data.append(time_val)
        self.force1_data.append(f1_val)
        self.force2_data.append(f2_val)
        self.setpoint_data.append(self.config['SET_FORCE']) # La consigna también se actualiza
        self.force1_curve.setData(list(self.time_data), list(self.force1_data))
        self.force2_curve.setData(list(self.time_data), list(self.force2_data))
        self.setpoint_curve.setData(list(self.time_data), list(self.setpoint_data))

    def update_flow_graph_data(self, time_val, measured_flow_val):
        """Actualiza los datos de la gráfica de flujo medido."""
        self.flow_time_data.append(time_val)
        self.flow_measured_data.append(measured_flow_val)
        # La curva de flujo impuesto se actualizará con update_pid_output

        self.flow_measured_curve.setData(list(self.flow_time_data), list(self.flow_measured_data))

    def update_pid_output_data(self, force_control_val, flow_control_val):
        """Actualiza la gráfica de flujo impuesto por el PID."""
        # Se asume que este se llama después de update_flow_graph_data
        if len(self.flow_time_data) > len(self.flow_commanded_data):
             # Si el thread de control tiene un nuevo punto de tiempo/flujo medido,
             # agregamos el valor de flujo controlado.
            self.flow_commanded_data.append(flow_control_val)
            self.flow_commanded_curve.setData(list(self.flow_time_data), list(self.flow_commanded_data))

    def update_status_bar(self, message):
        self.statusBar.showMessage(message)

    def show_error_message(self, message):
        QMessageBox.critical(self, "Error del Sistema", message)
        self.statusBar.showMessage(f"Error crítico: {message}")
        self.stop_experiment() # Asegurar que el experimento se detenga en caso de error crítico

    def toggle_experiment(self):
        if self.control_thread and self.control_thread.isRunning():
            self.stop_experiment()
        else:
            self.start_experiment()

    def start_experiment(self):
        # Leer y validar parámetros de la GUI antes de iniciar
        try:
            self.config['SET_FORCE'] = float(self.set_force_input.text())
            self.config['Kp'] = float(self.kp_input.text())
            self.config['Ki'] = float(self.ki_input.text())
            self.config['Kd'] = float(self.kd_input.text())
            self.config['TIME_EXPERIMENT'] = int(self.time_experiment_input.text())

            # Limpiar gráficas para un nuevo experimento
            self.time_data.clear()
            self.force1_data.clear()
            self.force2_data.clear()
            self.setpoint_data.clear()
            self.flow_time_data.clear()
            self.flow_measured_data.clear()
            self.flow_commanded_data.clear()
            self.force1_curve.setData([], [])
            self.force2_curve.setData([], [])
            self.setpoint_curve.setData([], [])
            self.flow_measured_curve.setData([], [])
            self.flow_commanded_curve.setData([], [])


            self.statusBar.showMessage("Iniciando componentes...")
            self.start_stop_button.setText("Detener Experimento")
            self.start_stop_button.setStyleSheet("background-color: lightcoral;")

            # Deshabilitar edición de parámetros durante el experimento
            self.set_force_input.setEnabled(False)
            self.kp_input.setEnabled(False)
            self.ki_input.setEnabled(False)
            self.kd_input.setEnabled(False)
            self.time_experiment_input.setEnabled(False)
            self.apply_config_button.setEnabled(False) # También deshabilitar el botón de aplicar configuración

            # Crear y arrancar el hilo de control
            self.control_thread = ControlThread(self.config)
            self.control_thread.force_data_updated.connect(self.update_graph_data)
            self.control_thread.flow_data_updated.connect(self.update_flow_graph_data)
            self.control_thread.pid_output_updated.connect(self.update_pid_output_data)
            self.control_thread.experiment_finished.connect(self.stop_experiment) # Conectar al final del experimento
            self.control_thread.status_message.connect(self.update_status_bar)
            self.control_thread.error_occurred.connect(self.show_error_message)
            self.control_thread.start()

        except ValueError:
            QMessageBox.warning(self, "Entrada Inválida", "Por favor, introduce valores numéricos válidos en todos los campos.")
            self.statusBar.showMessage("Error: Valores de entrada inválidos.")
        except Exception as e:
            QMessageBox.critical(self, "Error al Iniciar", f"Ocurrió un error inesperado al intentar iniciar: {e}")
            self.statusBar.showMessage(f"Error al iniciar: {e}")
            # Reset button 
            self.start_stop_button.setText("Iniciar Experimento")
            self.start_stop_button.setStyleSheet("background-color: lightgreen;")

    def stop_experiment(self):
        if self.control_thread:
            try: 
                self.control_thread.running = False # Stops the execution of the control thread 
                #self.control_thread.stop() # No se debe llamar al método stop del hilo de control 
                self.control_thread.plot_and_save_data(self.control_thread.folder_path, self.control_thread.timestamp, self.control_thread._values_time_flow_rate, self.control_thread._values_F_syringe1, self.control_thread._values_F_syringe2, self.control_thread._values_flow_rate, self.control_thread._values_flow_control, self.control_thread._values_setpoint) # Generar gráficas PNG 
                self.control_thread.wait() # Espera a que el hilo termine
                self.control_thread = None
            except Exception:
                pass 

        self.start_stop_button.setText("Iniciar Experimento")
        self.start_stop_button.setStyleSheet("background-color: lightgreen;")

        # Habilitar edición de parámetros
        self.set_force_input.setEnabled(True)
        self.kp_input.setEnabled(True)
        self.ki_input.setEnabled(True)
        self.kd_input.setEnabled(True)
        self.time_experiment_input.setEnabled(True)
        self.apply_config_button.setEnabled(True)
        self.statusBar.showMessage("Experimento detenido. Listo para un nuevo inicio.")

    def do_calibration(self):
        try:
            serialPump = None
            serialArduino = None

            # --- Inicializar puertos temporalmente ---
            serialPump = initialize_port(self.config['PORT_PUMP'], self.config['BAUDRATE_PUMP'], self.config['TIMEOUT_PUMP'])
            serialArduino = initialize_port(self.config['PORT_ARDUINO'], self.config['BAUDRATE_ARDUINO'], self.config['TIMEOUT_ARDUINO'])

            # --- Verificar puertos ---
            if not serialPump or not serialPump.is_open:
                raise RuntimeError("Bomba no inicializada. No se puede continuar con la calibración.")
            if not serialArduino or not serialArduino.is_open:
                raise RuntimeError("Arduino no inicializado. No se puede continuar con la calibración.")

            # --- Move pump backwards ---
            if serialPump and serialPump.is_open:
                self.statusBar.showMessage("Moviendo bomba hacia atrás...")
                QApplication.processEvents(QEventLoop.AllEvents) #Forces status bar to show the message instead of freeze 
                #Configuring the pump to move back
                commands_config_default = [
                'DIA 7.500', #7.5mm for glass syringes, 9mm for plastic syringes 
                'CLD INF',
                'DIR WDR',
                'RAT 1.000 MM']
                configure_pump(serialPump, commands_config_default)
                #start movement
                send_command_pump(serialPump, 'RUN')
                time.sleep(1.0)
                send_command_pump(serialPump, 'STP')
                # restore forward direction
                send_command_pump(serialPump, 'DIR INF')
            else:
                self.statusBar.showMessage("WARN: Bomba no inicializada; no se puede mover.")
                
            # --- Resetear Arduino ---
            if serialArduino and serialArduino.is_open:
                ## Toggling the DTR signal resets the Arduino, initiating the calibration routine. During this process, ensure that the sensors do **not** make contact with the syringes.
                self.statusBar.showMessage("Reseteando Arduino...")
                QApplication.processEvents(QEventLoop.AllEvents)
                serialArduino.reset_input_buffer()
                serialArduino.reset_output_buffer()
                serialArduino.setDTR(False) # hacer el reset mediante DTR
                time.sleep(0.1)
                serialArduino.setDTR(True)
                time.sleep(2) #  esperar a que Arduino arranque
                serialArduino.reset_input_buffer()
                serialArduino.reset_output_buffer()
            else:
                self.statusBar.showMessage("WARN: Arduino no inicializado; no se puede resetear.")

        except Exception as e:
            QMessageBox.critical(self, "Error al calibrar", str(e))
            return
        finally:
            if serialArduino and serialArduino.is_open: 
                serialArduino.close()
            if serialPump and serialPump.is_open: 
                serialPump.close()

    def system_calibration(self):
        # Initial force sensor calibration and pump backward movement. Open the ports temporarily, perform the calibration, then close them.
        try: 
            # Case 1: The button is pushed when the experiment is running 
            if self.control_thread and self.control_thread.isRunning():
                QMessageBox.warning(self,
                "Acción no permitida\n",
                "No se puede calibrar mientras el experimento está en ejecución.")
                self.statusBar.showMessage("Calibración bloqueada: experimento en ejecución.")
                return
            
            # Case 2: The button is pushed before the start of the experiment 
            self.calibration_button.setText("Calibrando Sistema...")
            self.calibration_button.setStyleSheet("background-color: lightcoral;")
            QApplication.processEvents()
            
            self.do_calibration()

            self.calibration_button.setText("Calibración de Sistema")
            self.calibration_button.setStyleSheet("background-color: #FFB347;")
            self.statusBar.showMessage("Calibracion completada.")
        except Exception as e:
            QMessageBox.critical(self, "Error al Calibrar", f"Ocurrió un error inesperado al intentar calibrar: {e}")
            self.statusBar.showMessage(f"Error al calibrar: {e}")
            # Reset button 
            self.calibration_button.setText("Calibración de Sistema")
            self.calibration_button.setStyleSheet("background-color: #FFB347;")

    def apply_configuration(self):
        try:
            self.config['INITIAL_FLOW'] = float(self.initial_flow_input.text())
            self.config['MIN_FLOW'] = float(self.min_flow_input.text())
            self.config['MAX_FLOW'] = float(self.max_flow_input.text())
            self.config['PORT_PUMP'] = self.port_pump_input.text()
            self.config['PORT_ARDUINO'] = self.port_arduino_input.text()
            self.config['PORT_FLOWMETER'] = self.port_flowmeter_input.text()

            # Opcional: Validar rangos MIN_FLOW < MAX_FLOW, etc.

            QMessageBox.information(self, "Configuración Aplicada", "Los nuevos parámetros de configuración han sido aplicados.")
            self.statusBar.showMessage("Configuración actualizada.")
        except ValueError:
            QMessageBox.warning(self, "Entrada Inválida", "Por favor, introduce valores numéricos válidos en los campos de flujo.")
            self.statusBar.showMessage("Error: Valores de configuración inválidos.")
        except Exception as e:
            QMessageBox.critical(self, "Error al Aplicar Configuración", f"Ocurrió un error inesperado: {e}")
            self.statusBar.showMessage(f"Error al aplicar configuración: {e}")

    def closeEvent(self, event):
        # Asegurarse de detener el hilo de control si está corriendo al cerrar la ventana
        if self.control_thread and self.control_thread.isRunning():
            reply = QMessageBox.question(self, 'Cerrar Aplicación',
                                         "El experimento está en curso. ¿Deseas detenerlo y salir?",
                                         QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if reply == QMessageBox.Yes:
                self.stop_experiment()
                event.accept()
            else:
                event.ignore()
        else:
            event.accept()


# --- PUNTO DE ENTRADA DE LA APLICACIÓN ---
if __name__ == "__main__":
    # Configuración de pyqtgraph para un fondo blanco por defecto
    pg.setConfigOption('background', 'w')
    pg.setConfigOption('foreground', 'k')

    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())