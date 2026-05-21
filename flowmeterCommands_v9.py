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

## Assigned functions for the flow sensor
def create_message():
    board_id = 0x0 # Flow sensor communication parameters
    msg_type = 0x02
    variable_location = 73
    stx = 0x02
    id_byte = (0xF << 4) | (board_id & 0xF)
    variable_msb = (variable_location >> 8) & 0xFF # 1Byte
    variable_lsb = variable_location & 0xFF # 1Byte
    unused_bytes = [0x00] * 6
    message_without_checksum = [stx, id_byte, msg_type, variable_msb, variable_lsb] + unused_bytes
    checksum = calculate_checksum(message_without_checksum)
    return bytearray(message_without_checksum + [checksum])

def calculate_checksum(message_without_checksum):
    checksum = 0
    for byte in message_without_checksum:
        checksum ^= byte
    return checksum
