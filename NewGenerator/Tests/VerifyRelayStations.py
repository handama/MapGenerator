"""Check relay placements, bridge landings and socket turns beside lower treads."""
import argparse
from pathlib import Path
import subprocess

from VerifyPathCurves import instrumented_cli

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    src = Path(__file__).resolve().parents[1]
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--ini', type=Path, default=src.parent / '相关INI/temperatmd.ini')
    parser.add_argument('--tiles', type=Path, default=src.parents[1] / 'Release/MapGenerator-master/Tile资源/温和')
    args = parser.parse_args()
    cli = src.parent / 'Release/NewGenerator/Win32/Release/NewGeneratorCli.exe'
    source = (src / 'Tests/RelayStationCases.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out, cli, 'Main.cpp', source, replacements={Path('PathStations.cpp'): ''})
    subprocess.run([test, args.ini, args.tiles], check=True)
    source = (src / 'Tests/SocketClearanceCases.cpp').read_text(encoding='utf-8')
    socket_test = instrumented_cli(args.out / 'sockets', cli, 'Main.cpp', source)
    subprocess.run([socket_test, args.ini, args.tiles], check=True)
    source = (src / 'Tests/BankTurnCases.cpp').read_text(encoding='utf-8')
    turn_test = instrumented_cli(args.out / 'turns', cli, 'Main.cpp', source, replacements={Path('IslandHighways.cpp'): ''})
    subprocess.run([turn_test, args.ini, args.tiles], check=True)
