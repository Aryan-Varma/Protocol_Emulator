#!/usr/bin/env python3
"""
Two-pass assembler for the Hybrid Protocol Emulator ASIC (64 x 16-bit IMEM).
Uses Python standard library only.

Usage:
  python3 sw/asm.py input.asm            # human-readable listing (addr: hex  source)
  python3 sw/asm.py input.asm --hex      # one 4-digit hex word per line ($readmemh)
  python3 sw/asm.py input.asm --bin out.bin  # raw big-endian bytes for SPI upload
"""

import re
import sys

IMEM_DEPTH = 64

BANKS = {"UIO_OUT": 0, "UIO_OE": 1, "PROTO_OUT": 2}
SET_OPS = {"ASSIGN": 0, "SET": 1, "CLR": 2, "TOG": 3, "TOGGLE": 3}

WAIT_SRCS = {
    **{f"UIO{i}": i for i in range(8)},
    **{f"PROTO_IN{i}": 8 + i for i in range(5)},
    **{f"PIN{i}": 8 + i for i in range(5)},
    "TX_NE": 13,
    "RX_NF": 14,
    "PACE_TICK": 15,
}
WAIT_MODES = {"L": 0, "LOW": 0, "H": 1, "HIGH": 1, "R": 2, "RISE": 2, "F": 3, "FALL": 3}

SHIFT_DIRS = {"TX": 0, "RX": 1, "DUPLEX": 2}
FIFO_OPS = {"TX_SHF": 0, "SHF_RX": 1, "IMM": 2}

BR_CONDS = {
    "ALWAYS": 0, "TX_E": 1, "TX_F": 2, "RX_E": 3, "RX_F": 4,
    "TIMEOUT": 5, "TOUT": 5, "PAR_ERR": 6, "CRC_0": 7,
    "LAST_RX": 8, "RX_LIVE": 9, "USER_FLAG": 10,
}

CTRL_ACTS = {
    "NOP": 0, "CLR_CRC": 1, "CLR_PARITY": 2, "CHK_PARITY": 3, "CHK_CRC": 4,
    "RST_DIV": 5, "LOAD_LOOP_REG": 6, "CLR_TIMEOUT": 7, "FLUSH_SHIFTER": 8,
    "CLR_STUFF": 9, "LOAD_LOOP_IMM": 10,
}

FLAG_OPS = {"SET": 0, "CLR": 1}


def parse_int(tok, lo, hi, lineno, name):
    val = int(tok, 0)
    if not (lo <= val <= hi):
        raise ValueError(f"Line {lineno}: {name} {val} out of range [{lo}..{hi}]")
    return val


def clean_line(raw):
    # Strip comments starting with ;, #, or //
    s = re.split(r"(;|#|//)", raw, maxsplit=1)[0]
    return s.strip()


def tokenize(stmt):
    return [t for t in re.split(r"[\s,]+", stmt.strip()) if t]


def assemble_lines(lines):
    # Pass 1: collect labels and instruction lines
    labels = {}
    items = []  # (pc, lineno, raw_stmt, tokens)
    pc = 0

    for lineno, raw in enumerate(lines, start=1):
        stmt = clean_line(raw)
        while stmt and ":" in stmt:
            head, tail = stmt.split(":", 1)
            lbl = head.strip()
            if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", lbl):
                raise ValueError(f"Line {lineno}: invalid label '{lbl}'")
            if lbl in labels:
                raise ValueError(f"Line {lineno}: duplicate label '{lbl}'")
            labels[lbl] = pc
            stmt = tail.strip()
        if not stmt:
            continue
        if pc >= IMEM_DEPTH:
            raise ValueError(f"Line {lineno}: program exceeds {IMEM_DEPTH}-line IMEM")
        items.append((pc, lineno, stmt, tokenize(stmt)))
        pc += 1

    def resolve_target(tok, lineno):
        if tok in labels:
            return labels[tok]
        return parse_int(tok, 0, IMEM_DEPTH - 1, lineno, "target")

    # Pass 2: encode 16-bit machine words matching src/pe_core.v
    words = []
    for addr, lineno, stmt, toks in items:
        op = toks[0].upper()
        args = toks[1:]

        if op == "NOP":
            word = (7 << 12) | (0 << 8)

        elif op == "DELAY":
            # DELAY <1..2048> [PACE|RAW]
            if len(args) not in (1, 2):
                raise ValueError(f"Line {lineno}: DELAY <1..2048> [PACE|RAW]")
            cycles = parse_int(args[0], 1, 2048, lineno, "DELAY cycles")
            clk_sel = 0
            if len(args) == 2:
                sel = args[1].upper()
                if sel == "RAW":
                    clk_sel = 1
                elif sel == "PACE":
                    clk_sel = 0
                else:
                    raise ValueError(f"Line {lineno}: unknown DELAY clock '{args[1]}'")
            word = (0 << 12) | (clk_sel << 11) | (cycles - 1)

        elif op == "SET":
            # SET <UIO_OUT|UIO_OE|PROTO_OUT> <ASSIGN|SET|CLR|TOG> <val 0..255>
            if len(args) != 3:
                raise ValueError(f"Line {lineno}: SET <bank> <op> <val>")
            bank = BANKS[args[0].upper()]
            sop = SET_OPS[args[1].upper()]
            val = parse_int(args[2], 0, 255, lineno, "SET val")
            word = (1 << 12) | (bank << 10) | (sop << 8) | val

        elif op == "WAIT":
            # WAIT <src> [L|H|R|F] [TOUT <1..32>]   (TOUT unit = 8 pace ticks)
            if len(args) < 1:
                raise ValueError(f"Line {lineno}: WAIT <src> <mode> [TOUT <1..32>]")
            src_name = args[0].upper()
            src = WAIT_SRCS[src_name]
            idx = 1
            if src_name == "PACE_TICK" and (idx >= len(args) or args[idx].upper() == "TOUT"):
                mode = 2
            else:
                mode = WAIT_MODES[args[idx].upper()]
                idx += 1
            tout_en, tout_val = 0, 0
            if idx < len(args):
                if args[idx].upper() != "TOUT" or idx + 1 >= len(args):
                    raise ValueError(f"Line {lineno}: expected 'TOUT <1..32>'")
                tout_en = 1
                tout_val = parse_int(args[idx + 1], 1, 32, lineno, "TOUT") - 1
                idx += 2
            if idx != len(args):
                raise ValueError(f"Line {lineno}: unexpected WAIT arg '{args[idx]}'")
            word = (2 << 12) | (src << 8) | (mode << 6) | (tout_en << 5) | tout_val

        elif op == "SHIFT":
            # SHIFT <TX|RX|DUPLEX> <bits 1..16> [CLK] [CHK] [OS] [OD]
            if len(args) < 2:
                raise ValueError(f"Line {lineno}: SHIFT <TX|RX|DUPLEX> <1..16> [CLK] [CHK] [OS] [OD]")
            sdir = SHIFT_DIRS[args[0].upper()]
            bits = parse_int(args[1], 1, 16, lineno, "SHIFT bits")
            flags = {a.upper() for a in args[2:]}
            bad = flags - {"CLK", "CHK", "OS", "OD"}
            if bad:
                raise ValueError(f"Line {lineno}: unknown SHIFT option(s) {sorted(bad)}")
            drv_clk = 1 if "CLK" in flags else 0
            use_chk = 1 if "CHK" in flags else 0
            os_en = 1 if "OS" in flags else 0
            od_en = 1 if "OD" in flags else 0
            word = (3 << 12) | (sdir << 10) | (drv_clk << 9) | (use_chk << 8) | ((bits - 1) << 4) | (os_en << 3) | (od_en << 2)

        elif op == "FIFO":
            # FIFO <TX_SHF|SHF_RX|IMM> [val 0..255]
            if len(args) < 1:
                raise ValueError(f"Line {lineno}: FIFO <TX_SHF|SHF_RX|IMM> [val]")
            fop = FIFO_OPS[args[0].upper()]
            imm = 0
            if fop == 2:
                if len(args) != 2:
                    raise ValueError(f"Line {lineno}: FIFO IMM requires a byte value")
                imm = parse_int(args[1], 0, 255, lineno, "FIFO IMM")
            elif len(args) != 1:
                raise ValueError(f"Line {lineno}: unexpected arg on FIFO {args[0]}")
            word = (4 << 12) | (fop << 10) | imm

        elif op == "LOOP":
            # LOOP <label|addr> [RELOAD]
            if len(args) not in (1, 2):
                raise ValueError(f"Line {lineno}: LOOP <target> [RELOAD]")
            tgt = resolve_target(args[0], lineno)
            reload_bit = 0
            if len(args) == 2:
                if args[1].upper() != "RELOAD":
                    raise ValueError(f"Line {lineno}: expected RELOAD, got '{args[1]}'")
                reload_bit = 1
            word = (5 << 12) | (reload_bit << 6) | tgt

        elif op == "BR":
            # BR [!]<cond> <label|addr>  (or BR ! <cond> <label|addr>)
            if len(args) == 3 and args[0] == "!":
                inv, cond_tok, tgt_tok = 1, args[1], args[2]
            elif len(args) == 2:
                if args[0].startswith("!"):
                    inv, cond_tok, tgt_tok = 1, args[0][1:], args[1]
                else:
                    inv, cond_tok, tgt_tok = 0, args[0], args[1]
            else:
                raise ValueError(f"Line {lineno}: BR [!]<cond> <target>")
            cond = BR_CONDS[cond_tok.upper()]
            tgt = resolve_target(tgt_tok, lineno)
            word = (6 << 12) | (cond << 8) | (inv << 7) | tgt

        elif op == "CTRL":
            # CTRL <action> [imm 0..255]
            if len(args) not in (1, 2):
                raise ValueError(f"Line {lineno}: CTRL <action> [imm]")
            act = CTRL_ACTS[args[0].upper()]
            imm = parse_int(args[1], 0, 255, lineno, "CTRL imm") if len(args) == 2 else 0
            word = (7 << 12) | (act << 8) | imm

        elif op == "FLAG":
            # FLAG <SET|CLR> <mask 0..255>
            if len(args) != 2:
                raise ValueError(f"Line {lineno}: FLAG <SET|CLR> <mask>")
            fop = FLAG_OPS[args[0].upper()]
            mask = parse_int(args[1], 0, 255, lineno, "FLAG mask")
            word = (8 << 12) | (fop << 8) | mask

        elif op == "HALT":
            # HALT [DONE|NODONE]  (default DONE)
            if len(args) > 1:
                raise ValueError(f"Line {lineno}: HALT [DONE|NODONE]")
            done_bit = 1
            if len(args) == 1:
                mode = args[0].upper()
                if mode == "DONE":
                    done_bit = 1
                elif mode == "NODONE":
                    done_bit = 0
                else:
                    raise ValueError(f"Line {lineno}: unknown HALT option '{args[0]}'")
            word = (9 << 12) | (done_bit << 11)

        else:
            raise ValueError(f"Line {lineno}: unknown opcode '{toks[0]}'")

        words.append((addr, word, stmt))

    return words


def main():
    args = sys.argv[1:]
    if not args or args[0] in ("-h", "--help"):
        print(__doc__.strip())
        sys.exit(0)

    path = args[0]
    with open(path, "r", encoding="utf-8") as f:
        words = assemble_lines(f.readlines())

    if "--hex" in args:
        for _, w, _ in words:
            print(f"{w:04X}")
    elif "--bin" in args:
        i = args.index("--bin")
        out_path = args[i + 1]
        data = bytearray()
        for _, w, _ in words:
            data.extend([(w >> 8) & 0xFF, w & 0xFF])
        with open(out_path, "wb") as f:
            f.write(data)
        print(f"Wrote {len(words)} instruction(s) ({len(data)} bytes) to {out_path}")
    else:
        for addr, w, stmt in words:
            print(f"{addr:02d}: 0x{w:04X}  ; {stmt}")
        print(f"; Total: {len(words)}/{IMEM_DEPTH} instructions")


if __name__ == "__main__":
    main()
