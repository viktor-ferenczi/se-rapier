"""Check that built shim libraries export exactly the C ABI functions defined in src/.

    python3 check_exports.py <libHavok.so | libHavok.dll>...

The expected names are the `pub extern "C" fn` and `*_setter!(Name, ...)` exports of
src/*.rs (the same rules gen_stubs.py uses). ELF exports come from `nm -D`, PE exports
and imports from `objdump -p`. A DLL may import only Windows system DLLs, so it loads
without a MinGW runtime next to it.
"""

import re
import subprocess
import sys
from pathlib import Path

SRC = Path(__file__).parent / "src"
MINGW_RUNTIME = re.compile(r"lib(gcc|winpthread|stdc\+\+)", re.I)


def expected() -> set[str]:
    names = set()
    for path in SRC.glob("*.rs"):
        text = path.read_text()
        names |= set(re.findall(r'pub (?:unsafe )?extern "C" fn (\w+)\s*\(', text))
        names |= set(re.findall(r"\w+_(?:getter|setter)!\(\s*(\w+)\s*,", text))
    return names


def run(*args: str) -> str:
    return subprocess.run(args, check=True, capture_output=True, text=True).stdout


def check(lib: Path, want: set[str]) -> list[str]:
    errors = []
    if lib.read_bytes()[:2] == b"MZ":
        dump = run("objdump", "-p", str(lib))
        table = dump.split("[Ordinal/Name Pointer] Table", 1)[-1].split("\n\n", 1)[0]
        got = set(re.findall(r"^\s*\[\s*\d+\]\s+(\w+)$", table, re.M))
        imports = re.findall(r"DLL Name: (\S+)", dump)
        errors += [
            f"imports MinGW runtime {d}" for d in imports if MINGW_RUNTIME.match(d)
        ]
        print(f"{lib.name}: imports {', '.join(imports)}")
    else:
        got = {
            fields[2]
            for fields in map(
                str.split, run("nm", "-D", "--defined-only", str(lib)).splitlines()
            )
            if len(fields) == 3 and fields[1] == "T"
        }
        glibc = sorted(
            set(re.findall(r"GLIBC_([\d.]+)", run("objdump", "-T", str(lib)))),
            key=lambda v: tuple(map(int, v.split("."))),
        )
        print(f"{lib.name}: needs glibc {glibc[-1] if glibc else '?'}")
    errors += [f"missing export {n}" for n in sorted(want - got)]
    errors += [f"unexpected export {n}" for n in sorted(got - want)]
    print(f"{lib.name}: {len(got)} exports, {len(want)} expected")
    return [f"{lib.name}: {e}" for e in errors]


def main() -> None:
    want = expected()
    errors = [e for lib in sys.argv[1:] for e in check(Path(lib), want)]
    print("\n".join(errors) or "OK")
    sys.exit(1 if errors else 0)


if __name__ == "__main__":
    main()
