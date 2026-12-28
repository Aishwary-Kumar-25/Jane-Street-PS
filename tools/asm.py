#!/usr/bin/env python3
"""
Assembler for the 16-bit Protocol Emulator ASIC ISA.
Usage: python tools/asm.py programs/spi.asm -o programs/spi.hex
"""

import argparse
import re
import sys

# Implemented opcodes (bits [15:13])
OPCODES = {
    "JMP":  0b000,
    "WAIT": 0b001,
    "IN":   0b010,
    "OUT":  0b011,
    "PUSH": 0b100,
    "PULL": 0b100,
    "SET":  0b101,
    "IRQ":  0b111,
    "NOP":  0b111,
}
OP_JMPY = 0b110  # Extended branch opcode emitted by JMP Y-- / !SE0 / SE0

# SET destinations (operand[7:5])
SET_DST = {
    "X":       0b000,
    "Y":       0b001,
    "PINS":    0b010,
    "UIO_OUT": 0b010,
    "PINDIRS": 0b011,
    "UIO_OE":  0b011,
    "PAGE":    0b100,
    "CRC":     0b101,
}

# JMP conditions (operand[7:6]) for OP_JMP (0b000)
JMP_COND = {
    "ALWAYS": 0b00,
    "X--":    0b01,
    "!PIN":   0b10,
    "PIN":    0b11,
}

# Extended JMP conditions (operand[7:6]) for OP_JMPY (0b110)
JMPY_COND = {
    "Y--":  0b00,
    "!SE0": 0b01,
    "SE0":  0b10,
}

def parse_int(token: str) -> int:
    return int(token, 0)  # Supports decimal, 0x..., 0b...

def strip_comments(line: str) -> str:
    line = re.sub(r"//.*", "", line)
    line = re.sub(r";.*", "", line)
    return line.strip()

def assemble(lines):
    # Pass 1: Collect labels (with optional .org <addr> directive) and clean instruction lines
    labels = {}
    instructions = []  # list of (lineno, addr, text)
    cur_addr = 0
    max_addr = 0

    for lineno, raw in enumerate(lines, start=1):
        line = strip_comments(raw)
        if not line:
            continue

        # Support .org <addr> directive for multi-page / dual-engine programs
        if line.upper().startswith(".ORG"):
            parts = line.split()
            if len(parts) != 2:
                raise ValueError(f"Line {lineno}: .org expects 1 address argument")
            new_addr = parse_int(parts[1])
            if not (0 <= new_addr <= 1023):
                raise ValueError(f"Line {lineno}: .org address out of range (0..1023): {new_addr}")
            cur_addr = new_addr
            continue

        # Handle label (e.g., "bit_loop:" or "bit_loop: OUT ...")
        if ":" in line:
            label_part, rest = line.split(":", 1)
            label = label_part.strip()
            if label in labels:
                raise ValueError(f"Line {lineno}: Duplicate label '{label}'")
            labels[label] = cur_addr
            line = rest.strip()
            if not line:
                continue

        if cur_addr > 1023:
            raise ValueError(f"Line {lineno}: Program exceeds 1024-word instruction memory")
        instructions.append((lineno, cur_addr, line))
        if cur_addr + 1 > max_addr:
            max_addr = cur_addr + 1
        cur_addr += 1

    # Pass 2: Encode each instruction into 16 bits with page-aware JMP checking
    # Note: Tracks active jmp_page updated by SET PAGE, <0..15> (and initialized to 0).
    machine_map = {}
    active_page = 0
    for lineno, addr, line in instructions:
        delay = 0
        side_en = 0
        side_val = 0

        # Extract optional delay: [0..7]
        m_delay = re.search(r"\[(\d+)\]", line)
        if m_delay:
            delay = int(m_delay.group(1))
            if not (0 <= delay <= 7):
                raise ValueError(f"Line {lineno}: Delay must be 0..7, got {delay}")
            line = line[:m_delay.start()] + line[m_delay.end():]

        # Extract optional side-set: side 0 or side 1
        m_side = re.search(r"\bside\s+([01])\b", line, flags=re.IGNORECASE)
        if m_side:
            side_en = 1
            side_val = int(m_side.group(1))
            line = line[:m_side.start()] + line[m_side.end():]

        # Tokenize mnemonic and arguments
        parts = [p.strip() for p in re.split(r"[\s,]+", line.strip()) if p.strip()]
        if not parts:
            raise ValueError(f"Line {lineno}: Missing instruction mnemonic")
        mnemonic = parts[0].upper()
        args = parts[1:]

        if mnemonic not in OPCODES:
            raise ValueError(f"Line {lineno}: Unknown or unimplemented instruction '{mnemonic}'")

        opcode = OPCODES[mnemonic]
        operand = 0

        if mnemonic == "SET":
            if len(args) != 2:
                raise ValueError(f"Line {lineno}: SET expects 2 args (dst, imm5)")
            dst_name = args[0].upper()
            if dst_name not in SET_DST:
                raise ValueError(f"Line {lineno}: Unknown SET dst '{args[0]}'")
            imm5 = parse_int(args[1])
            if not (0 <= imm5 <= 31):
                raise ValueError(f"Line {lineno}: SET imm5 out of range (0..31): {imm5}")
            if dst_name == "PAGE":
                if not (0 <= imm5 <= 15):
                    raise ValueError(f"Line {lineno}: SET PAGE out of range (0..15): {imm5}")
                active_page = imm5
            operand = (SET_DST[dst_name] << 5) | imm5

        elif mnemonic == "OUT":
            if len(args) == 0:
                operand = 0
            elif len(args) == 1:
                a0 = args[0].upper()
                if a0 in ("PINDIRS", "UIO_OE"):
                    operand = (0b011 << 5)
                elif a0 in ("PINS", "UIO_OUT"):
                    operand = (0b010 << 5)
                else:
                    cnt = parse_int(args[0])
                    if not (1 <= cnt <= 31):
                        raise ValueError(f"Line {lineno}: OUT bit count out of range (1..31): {cnt}")
                    operand = cnt
            elif len(args) == 2:
                a0 = args[0].upper()
                if a0 in ("PINDIRS", "UIO_OE"):
                    dst = 0b011
                elif a0 in ("PINS", "UIO_OUT"):
                    dst = 0b010
                else:
                    raise ValueError(f"Line {lineno}: Unknown OUT destination '{args[0]}'")
                cnt = parse_int(args[1])
                if not (1 <= cnt <= 31):
                    raise ValueError(f"Line {lineno}: OUT bit count out of range (1..31): {cnt}")
                operand = (dst << 5) | cnt
            else:
                raise ValueError(f"Line {lineno}: OUT expects 0, 1, or 2 args")

        elif mnemonic == "IN":
            if len(args) == 0:
                operand = 0
            elif len(args) == 1:
                cnt = parse_int(args[0])
                if not (1 <= cnt <= 31):
                    raise ValueError(f"Line {lineno}: IN bit count out of range (1..31): {cnt}")
                operand = cnt
            else:
                raise ValueError(f"Line {lineno}: IN expects 0 or 1 arg (bit count 1..31)")


        elif mnemonic == "JMP":
            if len(args) == 1:
                cond = JMP_COND["ALWAYS"]
                target_tok = args[0]
            elif len(args) == 2:
                cond_name = args[0].upper()
                if cond_name in JMP_COND:
                    cond = JMP_COND[cond_name]
                elif cond_name in JMPY_COND:
                    opcode = OP_JMPY
                    cond = JMPY_COND[cond_name]
                else:
                    raise ValueError(f"Line {lineno}: Unknown JMP condition '{args[0]}'")
                target_tok = args[1]
            else:
                raise ValueError(f"Line {lineno}: JMP expects 1 or 2 args")

            if target_tok in labels:
                target_addr = labels[target_tok]
                target_page = target_addr >> 6
                if target_page != active_page:
                    raise ValueError(
                        f"Line {lineno}: JMP target '{target_tok}' is at addr {target_addr} "
                        f"(page {target_page}), but active PAGE is {active_page}; "
                        f"emit 'SET PAGE, {target_page}' first"
                    )
                target = target_addr & 0x3F
            else:
                target_addr = parse_int(target_tok)
                if not (0 <= target_addr <= 1023):
                    raise ValueError(f"Line {lineno}: JMP target out of range (0..1023): {target_addr}")
                if target_addr > 63:
                    target_page = target_addr >> 6
                    if target_page != active_page:
                        raise ValueError(
                            f"Line {lineno}: JMP target {target_addr} is on page {target_page}, "
                            f"but active PAGE is {active_page}; emit 'SET PAGE, {target_page}' first"
                        )
                    target = target_addr & 0x3F
                else:
                    target = target_addr
            operand = (cond << 6) | target

        elif mnemonic == "WAIT":
            # WAIT SE0 | WAIT !SE0 | WAIT <pol 0|1>, SE0 | WAIT <pol 0|1>, <pin_idx 0..7>
            if len(args) == 1:
                tok = args[0].upper()
                if tok == "SE0":
                    operand = (1 << 7) | (1 << 6)
                elif tok == "!SE0":
                    operand = (0 << 7) | (1 << 6)
                else:
                    raise ValueError(f"Line {lineno}: WAIT with 1 arg expects SE0 or !SE0, got '{args[0]}'")
            elif len(args) == 2:
                pol = parse_int(args[0])
                if pol not in (0, 1):
                    raise ValueError(f"Line {lineno}: WAIT polarity must be 0 or 1, got {pol}")
                if args[1].upper() == "SE0":
                    operand = (pol << 7) | (1 << 6)
                else:
                    idx = parse_int(args[1])
                    if not (0 <= idx <= 7):
                        raise ValueError(f"Line {lineno}: WAIT pin index out of range (0..7): {idx}")
                    operand = (pol << 7) | idx
            else:
                raise ValueError(f"Line {lineno}: WAIT expects 1 (SE0/!SE0) or 2 args (pol, pin_idx/SE0)")

        elif mnemonic in ("PUSH", "PULL"):
            is_pull = 1 if mnemonic == "PULL" else 0
            block = 0
            if len(args) > 1:
                raise ValueError(f"Line {lineno}: {mnemonic} expects 0 or 1 arg (BLOCK/NOBLOCK)")
            if len(args) == 1:
                mode = args[0].upper()
                if mode == "BLOCK":
                    block = 1
                elif mode == "NOBLOCK":
                    block = 0
                else:
                    raise ValueError(f"Line {lineno}: {mnemonic} mode must be BLOCK or NOBLOCK, got '{args[0]}'")
            operand = (is_pull << 7) | block

        elif mnemonic == "NOP":
            if args:
                raise ValueError(f"Line {lineno}: NOP does not take any arguments")
            operand = 0x00

        elif mnemonic == "IRQ":
            if len(args) > 1:
                raise ValueError(f"Line {lineno}: IRQ expects 0 or 1 argument")
            if not args:
                operand = 0x01
            elif args[0].upper() == "CLR":
                operand = 0x80
            else:
                operand = parse_int(args[0])
                if not (0 <= operand <= 255):
                    raise ValueError(f"Line {lineno}: IRQ operand out of range (0..255): {operand}")

        word = (opcode << 13) | (delay << 10) | (side_en << 9) | (side_val << 8) | operand
        machine_map[addr] = word

    nop_word = (OPCODES["NOP"] << 13)  # 0xE000
    return [machine_map.get(a, nop_word) for a in range(max_addr)]

def main():
    parser = argparse.ArgumentParser(description="Assemble .asm to .hex for proto_engine")
    parser.add_argument("input", help="Input .asm file")
    parser.add_argument("-o", "--output", required=True, help="Output .hex file")
    parser.add_argument("--pad", type=int, default=64, help="Pad output to N words (default: 64)")
    args = parser.parse_args()

    with open(args.input, "r") as f:
        lines = f.readlines()

    try:
        code = assemble(lines)
    except ValueError as e:
        print(f"Assembly error: {e}", file=sys.stderr)
        sys.exit(1)

    nop_word = (OPCODES["NOP"] << 13)  # 0xE000
    pad_count = max(0, args.pad - len(code))
    padded = code + [nop_word] * pad_count

    with open(args.output, "w") as f:
        for w in padded:
            f.write(f"{w:04X}\n")

    print(f"Assembled {len(code)} instructions -> {args.output}")
    for addr, w in enumerate(code):
        print(f"  [{addr:02d}] 0x{w:04X}")

if __name__ == "__main__":
    main()
