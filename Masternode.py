import numpy as np
from jaevan import *
import os
import serial.tools.list_ports
import time
import serial
import struct
import tempfile
import zlib
import heapq

resolution_warn = 100

UARTbusy = False

PingBack = False
PacketResponses = 0
def handlePacket(p: JaevanPacket):
    global PingBack, PacketResponses
    if p.destination != Destination.USB:
        return

    if p.command == GR_DIAG_COMMAND:
        PacketResponses += 1
        if p.dataLength == 2:
            if p.data[0] == 0xC7 and p.data[1] == 0xC8:
                PingBack = True

protocol = JaevanProtocol()
protocol.on_packet(handlePacket)

def serialize(data, byteorder="<", int_format="i"):
    fmt = byteorder
    values = []

    for item in data:
        if not isinstance(item, (tuple, list)):
            item = (item,)

        for value in item:
            if isinstance(value, int):
                fmt += int_format
            elif isinstance(value, float):
                fmt += "f"
            else:
                raise TypeError(f"Unsupported type: {type(value).__name__}")

            values.append(value)

    return bytearray(struct.pack(fmt, *values))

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
    writebuffer.append((packet.dataLength >> 8) & 0xFF)
    writebuffer.append(packet.dataLength & 0xFF)
    for i in range(packet.dataLength):
        if type(packet.data) != int:
            writebuffer.append(packet.data[i])
        else:
            writebuffer.append(packet.data)
    writebuffer.append(packet.checksumA)
    writebuffer.append(packet.checksumB)
    # Packet fields are bytes. The serializer defaults to 32-bit integers,
    # which would change the packet layout and prevent the device response.
    serial.write(serialize(writebuffer, int_format="B"))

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
                
GRPackets = []
packetPoints = []
resultPackets = []
MAX_MANDELBROT_POINTS_PER_PACKET = 121
MAX_ITERATIONS = 255


def createFractalColorPalette():
    palette = [(0, 0, 0)] * (MAX_ITERATIONS + 1)

    for i in range(MAX_ITERATIONS):
        # Point is inside the set
        if i == MAX_ITERATIONS:
            palette[i] = (0, 0, 0)
            continue

        t = i / (MAX_ITERATIONS - 1)

        # Wikipedia / polynomial palette
        r = int(9 * (1 - t) * t**3 * 255)
        g = int(15 * (1 - t)**2 * t**2 * 255)
        b = int(8.5 * (1 - t)**3 * t * 255)

        palette[i] = (r, g, b)

    palette[MAX_ITERATIONS] = (0, 0, 0)

    return palette


def reconstructPointValues(responses, pointIndicesPerPacket, pointCount):
    values = bytearray(pointCount)
    for packetIndex, response in enumerate(responses):
        if response is None:
            raise RuntimeError(
                f"Missing fractal response for packet {packetIndex}"
            )

        data = response.data
        if isinstance(data, int):
            data = bytes((data,))

        pointIndices = pointIndicesPerPacket[packetIndex]
        if (
            len(data) < 2
            or data[0] != 0xBA
            or data[1] != len(data) - 2
            or data[1] != len(pointIndices)
        ):
            raise ValueError(
                f"Invalid fractal response for packet {packetIndex}: "
                f"expected {len(pointIndices)} results, got "
                f"{data[1] if len(data) > 1 and data[0] == 0xBA else 'invalid payload'}"
            )

        for pointIndex, value in zip(pointIndices, data[2:]):
            values[pointIndex] = value

    return values


def sendPacketPool(packets, command):
    portCount = len(serialPorts)
    protocols = []
    responseReady = [False] * portCount
    activePacket = [-1] * portCount
    responsePackets = [None] * len(packets)

    for port in range(portCount):
        portProtocol = JaevanProtocol()

        def receivePacket(packet, port=port):
            if (
                packet.command == command
                and packet.data
                and packet.data[0] == 0xBA
                and activePacket[port] >= 0
            ):
                responsePackets[activePacket[port]] = packet
                responseReady[port] = True

        portProtocol.on_packet(receivePacket)
        protocols.append(portProtocol)

    nextPacket = 0
    startTime = None
    for port in range(portCount):
        if nextPacket < len(packets):
            activePacket[port] = nextPacket
            if startTime is None:
                startTime = time.perf_counter_ns()
            sendJaevanPacket(serialPorts[port], packets[nextPacket])
            nextPacket += 1

    completed = 0
    while completed < len(packets):
        for port in range(portCount):
            ser = serialPorts[port]
            available = ser.in_waiting
            if available:
                for value in ser.read(available):
                    protocols[port].parse_byte(value)

            if responseReady[port]:
                responseReady[port] = False
                completed += 1
                print(
                    f"\rPacket pool: {completed}/{len(packets)}",
                    end="",
                    flush=True
                )
                if nextPacket < len(packets):
                    activePacket[port] = nextPacket
                    sendJaevanPacket(ser, packets[nextPacket])
                    nextPacket += 1
                else:
                    activePacket[port] = -1

    if packets:
        print()
        elapsedMs = (time.perf_counter_ns() - startTime) / 1_000_000
    else:
        elapsedMs = 0

    return responsePackets, elapsedMs


def startJulia(cReal: float, cImag: float, resolution: int):
    global points, GRPackets, packetPoints, resultPackets
    if resolution <= 0:
        print("Resolution must be greater than zero")
        return

    if len(serialPorts) == 0:
        print("No serial ports in cache, scanning...")
        scanComports()
        print("Done!")
        if len(serialPorts) == 0:
            print("No Graphical Calculators found")
            return

    maxsizeReal = 3.5
    maxsizeImag = 2.5
    resolutionStep = maxsizeReal / resolution
    imagResolution = max(1, round(maxsizeImag / resolutionStep))
    offsetReal = -resolutionStep * (resolution - 1) / 2
    offsetImag = -resolutionStep * (imagResolution - 1) / 2
    points = [
        (offsetReal + resolutionStep * i, offsetImag + resolutionStep * j)
        for i in range(resolution)
        for j in range(imagResolution)
    ]
    pointCount = len(points)
    bytesPerPacket = MAX_PAYLOAD - 1 - 4 * 2
    pointsPerPacket = min(
        bytesPerPacket // 8, MAX_MANDELBROT_POINTS_PER_PACKET
    )
    if pointsPerPacket <= 0:
        print("Packet payload is too small to hold a point")
        return

    GRPackets = []
    packetPointIndices = []
    packetPoints = []
    for start in range(0, pointCount, pointsPerPacket):
        pointBatch = points[start:start + pointsPerPacket]
        packetPoints.append(pointBatch)
        packetPointIndices.append(list(range(start, start + len(pointBatch))))
        payloadValues = [
            0xB9,
            len(pointBatch),
            (cReal, cImag),
            *pointBatch
        ]
        data = bytes(serialize(
            payloadValues, byteorder=">", int_format="B"
        ))
        checksum = JaevanProtocol.calculate_checksum(protocol, data)
        GRPackets.append(JaevanPacket(
            SYNC1, SYNC2, Destination.GR, JULIA_COMMAND,
            data, checksum.A, checksum.B
        ))

    responsePackets, elapsedMs = sendPacketPool(GRPackets, JULIA_COMMAND)
    resultPackets = responsePackets
    values = reconstructPointValues(
        responsePackets, packetPointIndices, pointCount
    )

    width = resolution
    height = imagResolution
    scanlines = bytearray()
    colorPalette = createFractalColorPalette()

    for y in range(height):
        scanlines.append(0)
        pointRow = height - 1 - y

        for x in range(width):
            v = values[x * height + pointRow]

            if v >= MAX_ITERATIONS:
                color = (0, 0, 0)
            else:
                # Gamma stretch to emulate higher iteration counts
                t = (v / (MAX_ITERATIONS - 1)) ** 0.65
                idx = min(int(t * (MAX_ITERATIONS - 1)), MAX_ITERATIONS - 1)
                color = colorPalette[idx]

            scanlines.extend(color)

    def pngChunk(chunkType, data):
        chunk = chunkType + data
        return struct.pack(">I", len(data)) + chunk + struct.pack(">I", zlib.crc32(chunk) & 0xFFFFFFFF)

    png = (b"\x89PNG\r\n\x1a\n"
           + pngChunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
           + pngChunk(b"IDAT", zlib.compress(bytes(scanlines)))
           + pngChunk(b"IEND", b""))
    filename = "Julia.png"
    tempFilename = None
    try:
        with tempfile.NamedTemporaryFile(
            dir=os.path.dirname(os.path.abspath(filename)),
            prefix=".Julia-",
            suffix=".tmp",
            delete=False
        ) as imageFile:
            tempFilename = imageFile.name
            imageFile.write(png)
        os.replace(tempFilename, filename)
    finally:
        if tempFilename and os.path.exists(tempFilename):
            os.remove(tempFilename)
    print(f"Julia image saved to {os.path.abspath(filename)}")
    print(f"Elapsed time: {elapsedMs:.2f} ms")


def startMandelbrot(resolution: int):
    global points, GRPackets, packetPoints, resultPackets
    if resolution <= 0:
        print("Resolution must be greater than zero")
        return

    if len(serialPorts) == 0:
        print("No serial ports in cache, scanning...")
        scanComports()
        print("Done!")
        if len(serialPorts) == 0:
            print("No Graphical Calculators found")
            return

    maxsizeReal = 3.5
    maxsizeImag = 2.5
    resolutionStep = maxsizeReal / resolution
    imagResolution = max(1, round(maxsizeImag / resolutionStep))
    centerReal = -0.5
    centerImag = 0.0
    offsetReal = centerReal - resolutionStep * (resolution - 1) / 2
    offsetImag = centerImag - resolutionStep * (imagResolution - 1) / 2
    points = [
        (offsetReal + resolutionStep * i, offsetImag + resolutionStep * j)
        for i in range(resolution)
        for j in range(imagResolution)
    ]
    pointCount = len(points)
    bytesPerPacket = MAX_PAYLOAD - 1 - 4 * 2
    pointsPerPacket = min(
        bytesPerPacket // 8, MAX_MANDELBROT_POINTS_PER_PACKET
    )
    if pointsPerPacket <= 0:
        print("Packet payload is too small to hold a point")
        return

    GRPackets = []
    packetPointIndices = []
    packetPoints = []
    for start in range(0, pointCount, pointsPerPacket):
        pointBatch = points[start:start + pointsPerPacket]
        packetPoints.append(pointBatch)
        packetPointIndices.append(list(range(start, start + len(pointBatch))))
        payloadValues = [0xB9, len(pointBatch), *pointBatch]
        data = bytes(serialize(
            payloadValues, byteorder=">", int_format="B"
        ))
        checksum = JaevanProtocol.calculate_checksum(protocol, data)
        GRPackets.append(JaevanPacket(
            SYNC1, SYNC2, Destination.GR, MANDELBROT_COMMAND,
            data, checksum.A, checksum.B
        ))

    responsePackets, elapsedMs = sendPacketPool(GRPackets, MANDELBROT_COMMAND)
    resultPackets = responsePackets
    values = reconstructPointValues(
        responsePackets, packetPointIndices, pointCount
    )

    width = resolution
    height = imagResolution
    scanlines = bytearray()
    colorPalette = createFractalColorPalette()

    for y in range(height):
        scanlines.append(0)
        pointRow = height - 1 - y

        for x in range(width):
            v = values[x * height + pointRow]

            if v >= MAX_ITERATIONS:
                color = (0, 0, 0)
            else:
                # Gamma stretch to emulate higher iteration counts
                t = (v / (MAX_ITERATIONS - 1)) ** 0.65
                idx = min(int(t * (MAX_ITERATIONS - 1)), MAX_ITERATIONS - 1)
                color = colorPalette[idx]

            scanlines.extend(color)

    def pngChunk(chunkType, data):
        chunk = chunkType + data
        return struct.pack(">I", len(data)) + chunk + struct.pack(">I", zlib.crc32(chunk) & 0xFFFFFFFF)

    png = (b"\x89PNG\r\n\x1a\n"
           + pngChunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
           + pngChunk(b"IDAT", zlib.compress(bytes(scanlines)))
           + pngChunk(b"IEND", b""))
    filename = "Mandelbrot.png"
    tempFilename = None
    try:
        with tempfile.NamedTemporaryFile(
            dir=os.path.dirname(os.path.abspath(filename)),
            prefix=".Mandelbrot-",
            suffix=".tmp",
            delete=False
        ) as imageFile:
            tempFilename = imageFile.name
            imageFile.write(png)
        os.replace(tempFilename, filename)
    finally:
        if tempFilename and os.path.exists(tempFilename):
            os.remove(tempFilename)
    print(f"Mandelbrot image saved to {os.path.abspath(filename)}")
    print(f"Elapsed time: {elapsedMs:.2f} ms")

MAX_SORT_VALUES_PER_PACKET = 255  # 2 header bytes + 4 * 255 = 1022 <= MAX_PAYLOAD


def startMergeSort(count: int):
    if count <= 0:
        print("Count must be greater than zero")
        return

    if len(serialPorts) == 0:
        print("No serial ports in cache, scanning...")
        scanComports()
        print("Done!")
        if len(serialPorts) == 0:
            print("No Graphical Calculators found")
            return

    values = np.random.randint(-1000, 1001, size=count).tolist()
    print("Unsorted array:")
    print(values)

    # Spread the array evenly over the nodes (at most 255 values per packet)
    chunkSize = min(MAX_SORT_VALUES_PER_PACKET, -(-count // len(serialPorts)))
    chunks = [values[i:i + chunkSize] for i in range(0, count, chunkSize)]

    packets = []
    for chunk in chunks:
        data = struct.pack(">BB" + "i" * len(chunk), 0xE1, len(chunk), *chunk)
        checksum = JaevanProtocol.calculate_checksum(protocol, data)
        packets.append(JaevanPacket(
            SYNC1, SYNC2, Destination.GR, MERGESORT_COMMAND,
            data, checksum.A, checksum.B
        ))

    # Every node merge sorts its own chunk
    responses, elapsedMs = sendPacketPool(packets, MERGESORT_COMMAND)

    sortedChunks = []
    for packetIndex, (chunk, response) in enumerate(zip(chunks, responses)):
        if response is None:
            raise RuntimeError(f"Missing merge sort response for packet {packetIndex}")
        data = response.data
        if (
            len(data) < 2
            or data[0] != 0xBA
            or data[1] != len(chunk)
            or len(data) != 2 + 4 * len(chunk)
        ):
            raise ValueError(f"Invalid merge sort response for packet {packetIndex}")
        sortedChunks.append(
            list(struct.unpack(">" + "i" * data[1], data[2:]))
        )

    # Final merge step of the merge sort: combine the sorted chunks on the master
    merged = list(heapq.merge(*sortedChunks))

    print("Sorted array:")
    print(merged)
    if merged == sorted(values):
        print("Verification: OK")
    else:
        print("Verification: FAILED")
    print(f"Nodes used: {len(chunks)}, elapsed time: {elapsedMs:.2f} ms")


NewResolution = 0
def checkResolution(resolution: int) -> int:
    if resolution > resolution_warn:
        print("High resolution, are you sure? (y/n)", end=" ")
        sure = input()
        if sure == "y":
            return 0
        else:
            print("Reinput resolution? (y/N)", end=" " )
            if sure == "y":
                print("New resolution:", end=" ")
                NewResolution = int(input())
                if checkResolution(NewResolution) == 0 or checkResolution(NewResolution) == 2:
                    return 2
            else:
                return 1
    else:
        return 0

def runFlopBench():
    if len(serialPorts) == 0:
        print("No serial ports in cache, scanning...")
        scanComports()
        print("Done!")
        if len(serialPorts) == 0:
            print("No Graphical Calculators found")
            return
    data = bytearray([0xD1])
    data.append(0x0F)
    data.append(0x08)
    data.append(0x08)
    data.append(0x0F)
    for i in range(8*15*2):
        n = struct.pack(">f", np.random.random())
        data.append(n[0])
        data.append(n[1])
        data.append(n[2])
        data.append(n[3])

    packet = JaevanPacket(
        SYNC1, SYNC2, Destination.GR, FLOP_BENCH_COMMAND, data, 0, 0
    )
    checksum = JaevanProtocol.calculate_checksum(protocol, packet.data)
    packet.checksumA = checksum.A
    packet.checksumB = checksum.B
    responses, _ = sendPacketPool(
        [packet] * len(serialPorts), FLOP_BENCH_COMMAND
    )

    for port, response in zip(serialPorts, responses):
        if response is None or len(response.data) != 5 or response.data[0] != 0xBA:
            raise ValueError(f"Invalid flop benchmark response from {port.name}")
        result = struct.unpack(">f", response.data[1:5])[0]
        print(f"{port.name}: {result}")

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
        print("   - Julia <real part of C> <imag part of C> <resolution> -starts a Julia set")
        print("   - Mandelbrot <resolution> -starts a centered Mandelbrot set")
        print("   - Flopbench -runs a FLOP benchmark on all connected nodes")
        print("   - Mergesort <count> -sorts <count> random numbers using the nodes")
        print()
    elif command == "scan":
        scanComports()
        print("Available Ports: ")
        for port in serialPorts:
            print("   - " + port.name)
    elif command == "Flopbench":
        runFlopBench()
    elif len(command.split(" ")) > 1:
        str = command.split(" ")
        if str[0].__contains__("Julia"):
            realC = float(str[1])
            imagC = float(str[2])
            resolution = int(str[3])
            if ((realC * realC + imagC * imagC) < 4.0):
                if checkResolution(resolution) == 0:
                    startJulia(realC, imagC, resolution)
                elif checkResolution(resolution) == 2:
                    resolution = NewResolution
                    startJulia(realC, imagC, resolution)
                else:
                    print("Aborted")
                    
            if ((realC * realC + imagC * imagC) >= 4.0):
                print("|C| too big (>= 2.0)")
        elif str[0].__contains__("Mandelbrot"):
            resolution = int(str[1])
            if checkResolution(resolution) == 0:
                startMandelbrot(resolution)
            elif checkResolution(resolution) == 2:
                resolution = NewResolution
                startMandelbrot(resolution)
            else:
                print("Aborted")
        elif str[0] == "Mergesort":
            startMergeSort(int(str[1]))
    else: 
        print(command + ": command not found")
        print("[Master Node]: type 'help' for a list of commands")


    
