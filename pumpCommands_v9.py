"""
#CODE DESCRIPTION
    This code was created to create a closed loop system of fluid flow with PID force control. The fluid is extruded using a double syringe pump actuated with a single motor and the force applied during the esxtrusion is recorded using two force sensors attached to the base of each of the syringes. The imposed flow using the syringe pump is checked using a flowmeter connected to one of the syringes. 

    Serial communication: 3 open ports in total for the syringe pump, arduino (for the force sensor value acquisition), and flowmeter.
    Inputs: Force 1 from syringe 1, force 2 from syringe 2 and flow from flowmeter connected to syringe 1. 
    Outputs: PID controlled force which is translated to flow values using the PID value as a correction factor = force_PID / force_set and fed cyclically to the syringe pump for constant adjustment.

#FUNCTION LIST
    def initialize_port(PORT, BAUDRATE, TIMEOUT): Start communication with devices at specified port names, baudrate and timeout.
    def send_command_pump(ser, command): Used to write and send commands to the pump 
    def configure_pump(ser): Makes use of the send_command_pump function to send the default syringe settings such as syringe diameter, flow rate, flow direction etc. 
    def continuous_flow_exp_pump(ser): Type of experiment to conduct. In this case it is a constant flow.
    def force2flowrate(flow_set, force_set, force_PID): Force measured from the sensor is translated to flow rate to feed back to the pump after the PID control loop.
    def create_message(board_id, msg_type, variable_location): A 12 byte message created to write to the flowmeter and establish commands. In this case it is only used to tell the flowmeter to start sending flow data thropughj the serial port. 
    def calculate_checksum(message_without_checksum): Calculates the checksum of the sent message. 

#CODE ARQUITECTURE
    The assigned functions are imported from their corresponding files. The global values are established. Each of the ports is initialized. The file directory and filename is created to save the upcoming data into a csv file. The Arduino is reset (via toggling DTR) and buffer data is cleared. The flowmeter and syringe pump are turned on and the code starts to read the force data from the arduino. Each of the upcoming force data is then fed into a PID control system to adjust the force such that it reaches a given set value. This adjustment is carried out by translating the force value into flow in order to adjust the actuator syringe pump accordingly. Once the total experiment time limit or if the user manually terminates the expoeriment, the ports are closed, all data is saved and the necessary graphs are plotted. 
"""
import time

## Assigned functions for the pump      
def send_command_pump(ser, command): # Mainly used to write to the pump 
    if ser is None or not ser.is_open:
        print("The serial port is not open.")
        return False
    command += '\r'
    try:
        ser.write(command.encode())
        print(f"Sent: {command.strip()}")
        
        response = ser.readline()
        if response:
            #print(f"Response: {respuesta}")
            return True
        else:
            print(f"No response has been received from the syringe pump for the command: {command.strip()}")
            return False
    except Exception as e:
        print(f"Error when sending command: {command.strip()} - {e}")
        return False
    
def configure_pump(ser, COMMAND_CONFIGURATION_DEFAULT):
    print("Configuring the pump...")
    for command in COMMAND_CONFIGURATION_DEFAULT:
        if not send_command_pump(ser, command):
            break

def continuous_flow_exp_pump(ser):
    print("........................................ Initiating the experiment - Activating the pump with the default flow settings ........................................")
    
    if not send_command_pump(ser, 'DIR INF') or not send_command_pump(ser, 'RUN'):
        return

def flow_change_exp(ser, flow_rate1, flow_rate2, flow_rate3, duration):
    print("........................................ Initiating the experiment - Activating the pump with the default flow settings ........................................")
    
    for rate in [flow_rate1, flow_rate2, flow_rate3]:
        if not send_command_pump(ser, f'RAT {rate:.3f}'):
            return
        time.sleep(duration)
       