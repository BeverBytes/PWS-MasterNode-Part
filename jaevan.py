from dataclasses import dataclass
from enum import IntEnum
from typing import Callable, Optional


SYNC1 = 0xAB
SYNC2 = 0xCD

MAX_PAYLOAD = 1023

# Commands
DATA_COMMAND = 0x01
GR_DIAG_COMMAND = 0x02
ESP_DIAG_COMMAND = 0x03
MANDELBROT_COMMAND = 0x04
JULIA_COMMAND = 0x05
FLOP_BENCH_COMMAND = 0x06
MERGESORT_COMMAND = 0x07


class Destination(IntEnum):
    NONE = 0
    USB = 1
    ESP = 2
    GR = 3


@dataclass
class Checksum:
    A: int = 0
    B: int = 0


@dataclass
class JaevanPacket:
    sync1: int
    sync2: int
    destination: int
    command: int
    data: bytes
    checksumA: int
    checksumB: int

    @property
    def dataLength(self):
        if type(self.data) != int:
            return len(self.data)
        else:
            return 1


class ParserState(IntEnum):
    SYNC1 = 0
    SYNC2 = 1
    DESTINATION = 2
    COMMAND = 3
    LENGTH1 = 4
    LENGTH2 = 5
    PAYLOAD = 6
    CHECKSUM_A = 7
    CHECKSUM_B = 8


class JaevanProtocol:

    def __init__(self):
        self.state = ParserState.SYNC1

        self.sync1 = 0
        self.sync2 = 0

        self.destination = Destination.NONE
        self.command = 0

        self.data_length = 0
        self.data_buffer = bytearray()

        self.bytes_read = 0

        self.checksumA = 0
        self.checksumB = 0

        self.callback: Optional[Callable[[JaevanPacket], None]] = None


    def on_packet(self, callback: Callable[[JaevanPacket], None]):
        self.callback = callback


    def calculate_checksum(self, data: bytes) -> Checksum:
        ck = Checksum()
        if type(data) != int:
            for b in data:
                ck.A = (ck.A + b) & 0xFF
                ck.B = (ck.B + ck.A) & 0xFF
        else:
            ck.A = (ck.A + data) & 0xFF
            ck.B = (ck.B + ck.A) & 0xFF

        return ck


    def calculate_checksum_packet(self, packet: JaevanPacket):
        return self.calculate_checksum(packet.data)


    def dispatch_packet(self):

        if self.destination != Destination.NONE and self.callback:

            packet = JaevanPacket(
                sync1=self.sync1,
                sync2=self.sync2,
                destination=self.destination,
                command=self.command,
                data=bytes(self.data_buffer),
                checksumA=self.checksumA,
                checksumB=self.checksumB
            )

            self.callback(packet)


    def parse_byte(self, b: bytes):
        if self.state == ParserState.SYNC1:

            if b == SYNC1:
                self.sync1 = b
                self.state = ParserState.SYNC2


        elif self.state == ParserState.SYNC2:
            if b == SYNC2:
                self.sync2 = b
                self.state = ParserState.DESTINATION
            else:
                self.state = ParserState.SYNC1


        elif self.state == ParserState.DESTINATION:

            if b == Destination.USB:
                self.destination = Destination.USB

            elif b == Destination.ESP:
                self.destination = Destination.ESP

            elif b == Destination.GR:
                self.destination = Destination.GR

            else:
                self.destination = Destination.NONE

            self.state = ParserState.COMMAND


        elif self.state == ParserState.COMMAND:

            if b in (
                DATA_COMMAND,
                GR_DIAG_COMMAND,
                ESP_DIAG_COMMAND,
                MANDELBROT_COMMAND,
                JULIA_COMMAND,
                FLOP_BENCH_COMMAND,
                MERGESORT_COMMAND
            ):
                self.command = b
                self.state = ParserState.LENGTH1

            else:
                self.state = ParserState.SYNC1


        elif self.state == ParserState.LENGTH1:

            self.data_length = b << 8
            self.state = ParserState.LENGTH2


        elif self.state == ParserState.LENGTH2:

            self.data_length |= b

            if self.data_length > MAX_PAYLOAD:
                self.state = ParserState.SYNC1
                return

            self.data_buffer.clear()
            self.bytes_read = 0

            if self.data_length == 0:
                self.state = ParserState.CHECKSUM_A
            else:
                self.state = ParserState.PAYLOAD


        elif self.state == ParserState.PAYLOAD:

            self.data_buffer.append(b)
            self.bytes_read += 1

            if self.bytes_read >= self.data_length:
                self.state = ParserState.CHECKSUM_A


        elif self.state == ParserState.CHECKSUM_A:

            self.checksumA = b
            self.state = ParserState.CHECKSUM_B


        elif self.state == ParserState.CHECKSUM_B:

            self.checksumB = b

            ck = self.calculate_checksum(self.data_buffer)

            if ck.A == self.checksumA and ck.B == self.checksumB:
                self.dispatch_packet()

            self.state = ParserState.SYNC1


    def parse(self, data: bytes):
        """
        Convenience function:
        Feed an entire byte stream.
        """

        for b in data:
            self.parse_byte(b)



def encode_packet(destination: int, command: int, payload: bytes = b"") -> bytes:

    if len(payload) > MAX_PAYLOAD:
        raise ValueError("Payload too large")

    header = bytes([
        SYNC1,
        SYNC2,
        destination,
        command,
        (len(payload) >> 8) & 0xFF,
        len(payload) & 0xFF
    ])

    ck = JaevanProtocol().calculate_checksum(payload)

    return (
        header +
        payload +
        bytes([
            ck.A,
            ck.B
        ])
    )