#!/usr/bin/env python3
"""
Assembler for the 16-bit Protocol Emulator ASIC ISA.
Usage: python tools/asm.py programs/spi.asm -o programs/spi.hex
"""

import argparse
import re
import sys

# Implemented opcodes (bits [15:13])
# Reserved/unimplemented in current RTL: FIFO (0b100), MOV (0b110)
OPCODES = {
    "JMP":  0b000,
    "WAIT": 0b001,
    "IN":   0b010,
    "OUT":  0b011,
    "SET":  0b101,
    "IRQ":  0b111,
    "NOP":  0b111,
}

# SET destinations (operand[7:5])
SET_DST = {
    "X":       0b000,
    "Y":       0b001,
    "PINS":    0b010,
    "UIO_OUT": 0b010,
    "PINDIRS": 0b011,
    "UIO_OE":  0b011,
}

# JMP conditions (operand[7:6])
JMP_COND = {
    "ALWAYS": 0b00,
    "X--":    0b01,
    "!PIN":   0b10,
    "PIN":    0b11,
}

def parse_int(token: str) -> int:
    return int(token, 0)  # Supports decimal, 0x..., 0b...

def strip_comments(line: str) -> str:
    line = re.sub(r"//.*", "", line)
    line = re.sub(r";.*", "", line)
    return line.strip()

def assemble(lines):
    # Pass 1: Collect labels and clean instruction lines
    labels = {}
    instructions = []

    for lineno, raw in enumerate(lines, start=1):
        line = strip_comments(raw)
        if not line:
            continue

        # Handle label (e.g., "bit_loop:" or "bit_loop: OUT ...")
        if ":" in line:
            label_part, rest = line.split(":", 1)
            label = label_part.strip()
            if label in labels:
                raise ValueError(f"Line {lineno}: Duplicate label '{label}'")
            labels[label] = len(instructions)
            line = rest.strip()
            if not line:
                continue

        instructions.append((lineno, line))

    if len(instructions) > 64:
        raise ValueError(f"Program too large: {len(instructions)} instructions (max 64)")

    # Pass 2: Encode each instruction into 16 bits
    machine_code = []
    for lineno, line in instructions:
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
            operand = (SET_DST[dst_name] << 5) | imm5

        elif mnemonic == "OUT":
            if len(args) == 1 and args[0].upper() in ("PINDIRS", "UIO_OE"):
                operand = (0b011 << 5)
            elif len(args) == 1 and args[0].upper() in ("PINS", "UIO_OUT"):
                operand = (0b010 << 5)
            elif len(args) != 0:
                raise ValueError(
                    f"Line {lineno}: OUT expects 0 args or 1 destination (PINS/PINDIRS); "
                    "bit counts are not supported in current RTL"
                )

        elif mnemonic == "IN":
            if len(args) != 0:
                raise ValueError(
                    f"Line {lineno}: IN expects 0 args in current RTL (always shifts 1 bit from in_pin_sel)"
                )


        elif mnemonic == "JMP":
            if len(args) == 1:
                cond = JMP_COND["ALWAYS"]
                target_tok = args[0]
            elif len(args) == 2:
                cond_name = args[0].upper()
                if cond_name not in JMP_COND:
                    raise ValueError(f"Line {lineno}: Unknown JMP condition '{args[0]}'")
                cond = JMP_COND[cond_name]
                target_tok = args[1]
            else:
                raise ValueError(f"Line {lineno}: JMP expects 1 or 2 args")

            target = labels[target_tok] if target_tok in labels else parse_int(target_tok)
            if not (0 <= target <= 63):
                raise ValueError(f"Line {lineno}: JMP target out of range (0..63): {target}")
            operand = (cond << 6) | target

        elif mnemonic == "WAIT":
            # WAIT <pol 0|1>, <pin_idx 0..7>
            if len(args) != 2:
                raise ValueError(f"Line {lineno}: WAIT expects 2 args (pol, pin_idx)")
            pol = parse_int(args[0]) & 0x1
            idx = parse_int(args[1]) & 0x7
            operand = (pol << 7) | idx

        elif mnemonic == "NOP":
            if args:
                raise ValueError(f"Line {lineno}: NOP does not take any arguments")
            operand = 0x00

        elif mnemonic == "IRQ":
            if len(args) > 1:
                raise ValueError(f"Line {lineno}: IRQ expects 0 or 1 argument")
            operand = parse_int(args[0]) if args else 0x00
            if not (0 <= operand <= 255):
                raise ValueError(f"Line {lineno}: IRQ operand out of range (0..255): {operand}")

        word = (opcode << 13) | (delay << 10) | (side_en << 9) | (side_val << 8) | operand
        machine_code.append(word)

    return machine_code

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
