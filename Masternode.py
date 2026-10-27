from jaevan import *
import os
import serial.tools.list_ports
import time
import serial

density_warn = 100



UARTbusy = False

PingBack = False
def handlePacket(p: JaevanPacket):
    global PingBack
    if p.destination != Destination.USB:
        return

    if p.command == GR_DIAG_COMMAND:
        if p.dataLength == 2:
            if p.data[0] == 0xC7 and p.data[1] == 0xC8:
                PingBack = True

protocol = JaevanProtocol()
protocol.on_packet(handlePacket)

def clearScreen():
    if os.name == "nt":
        os.system("cls")
    else:
        os.system("clear")

def sendJaevanPacket(serial: serial.Serial, packet: JaevanPacket):
    writebuffer = []
    writebuffer.append(packet.sync1)
    writebuffer.append(packet.sync2)
    writebuffer.append(int(packet.destination))
    writebuffer.append(packet.command)
    if packet.dataLength <= 255:
        writebuffer.append(0)
    writebuffer.append(packet.dataLength)
    for i in range(packet.dataLength):
        if type(packet.data) != int:
            writebuffer.append(packet.data[i])
        else:
            writebuffer.append(packet.data)
    writebuffer.append(packet.checksumA)
    writebuffer.append(packet.checksumB)
    serial.write(writebuffer)

serialPorts = []

def scanComports():
    for port in serialPorts:
        port.close()
        serialPorts.remove(port)
    ports = serial.tools.list_ports.comports()
    for port in ports:
        ser = serial.Serial( port=port.device, baudrate=230400, timeout=1, parity="E", stopbits=1)
        if ser.is_open:
            p = JaevanPacket(SYNC1, SYNC2, Destination.GR, GR_DIAG_COMMAND, 0xC7, 0, 0)
            checksum = JaevanProtocol.calculate_checksum(protocol, p.data)
            p.checksumA = checksum.A
            p.checksumB = checksum.B
            sendJaevanPacket(ser, p)
            startTime = time.time()
            timeOut = 1
            checked = False
            while timeOut > 0 and checked == False:
                rx = ser.read(1)
                if len(rx) > 0:
                    protocol.parse_byte(rx[0])
                if PingBack == True:
                    checked = True
                    serialPorts.append(ser)
                if startTime - time.time() <= -3:
                    timeOut = 0
                

def startMandelbrot():
    if len(serialPorts) == 0:
        print("No serial ports in cache, scanning...")
        scanComports()
        if len(serialPorts) == 0:
            print("No Graphical Calculators found")
            return

    

    
Newdensity = 0
def checkDensity(density: int) -> int:
    if density > density_warn:
        print("High density, are you sure? (y/n)", end=" ")
        sure = input()
        if sure == "y":
            return 0
        else:
            print("Reinput density? (y/N)", end=" " )
            if sure == "y":
                print("New density:", end=" ")
                Newdensity = int(input())
                if checkDensity(Newdensity) == 0 or checkDensity(Newdensity) == 2:
                    return 2
            else:
                return 1
    else:
        return 0


running = True


print("Master Node", end="\n\n")
while running:
    
    print(">", end=" ")
    command = input()

    if command == "quit":
        clearScreen()
        running = 0
    elif command == "help":
        print("Commands:")
        print("   - help -prints this message")
        print("   - quit -quits the program")
        print("   - scan -scans comports for possible nodes")
        print("   - mandelbrot <real part of C> <imag part of C> <Density> -starts a mandelbrot")
        print()
    elif command == "scan":
        scanComports()
        print("Available Ports: ")
        for port in serialPorts:
            print("   - " + port.name)
    elif len(command.split(" ")) > 1:
        str = command.split(" ")
        if str[0].__contains__("mandelbrot"):
            realC = float(str[1])
            imagC = float(str[2])
            density = int(str[3])
            if ((realC * realC + imagC * imagC) < 4.0):
                if checkDensity(density) == 0:
                    startMandelbrot(realC, imagC, density)
                elif checkDensity(density) == 2:
                    density = Newdensity
                    startMandelbrot(realC, imagC, density)
                else:
                    print("Aborted")
                    
            if ((realC * realC + imagC * imagC) >= 4.0):
                print("|C| too big (>= 2.0)")
    else: 
        print(command + ": command not found")
        print("[Master Node]: type 'help' for a list of commands")


    
