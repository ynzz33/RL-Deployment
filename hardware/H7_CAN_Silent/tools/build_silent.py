"""Build and audit H7 CAN-silent firmware. Does not flash any board."""
import argparse
import hashlib
import json
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--builder', type=Path, default=Path.home()/'.vscode/extensions/cl.eide-3.27.2/res/tools/win32/unify_builder/unify_builder.exe')
    args = parser.parse_args()
    config = json.loads((ROOT/'tools/eide_build_template.json').read_text(encoding='utf-8').replace('@PROJECT_ROOT@', str(ROOT).replace('\\', '/')))
    sources = []
    for entry in ET.parse(ROOT/'MDK-ARM/CtrBoard-H7_ALL.uvprojx').findall('.//FilePath'):
        path = (ROOT/'MDK-ARM'/entry.text.replace('\\', '/')).resolve()
        if path.suffix.lower() in {'.c', '.cpp', '.s'}:
            rel = path.relative_to(ROOT).as_posix()
            if not path.is_file():
                raise RuntimeError('Missing source: '+rel)
            if rel not in sources:
                sources.append(rel)
    config['sourceList'] = sources
    out = ROOT/'build/H7_CAN_Silent'
    out.mkdir(parents=True, exist_ok=True)
    params = ROOT/'build/silent.params'
    params.write_text(json.dumps(config, indent=2, ensure_ascii=False), encoding='utf-8')
    files = {ROOT/name for name in sources}
    for folder in config['incDirs']:
        files.update((ROOT/folder).glob('*.h'))
    files.add(ROOT/'MDK-ARM/CtrBoard-H7_ALL.sct')
    hashes = {path.relative_to(ROOT).as_posix():sha(path) for path in sorted(files)}
    run = subprocess.run([str(args.builder), '-p', str(params), '--no-color'], cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    (out/'build.log').write_bytes(run.stdout)
    print(run.stdout.decode('utf-8', errors='replace'))
    run.check_returncode()
    if any(sha(ROOT/name) != value for name,value in hashes.items()):
        raise RuntimeError('Sources changed during build')
    image = out/'H7_CAN_Silent.axf'
    fromelf = Path(config['toolchainLocation'])/'bin/fromelf.exe'
    symbols = subprocess.check_output([str(fromelf), '--text', '-s', str(image)])
    (out/'symbols.txt').write_bytes(symbols)
    banned = ['HAL_FDCAN_Start', 'HAL_FDCAN_AddMessageToTxFifoQ', 'HAL_FDCAN_ActivateNotification']
    for name in banned:
        if re.search(rb'\b'+name.encode()+rb'\b', symbols):
            raise RuntimeError('Forbidden CAN runtime symbol linked: '+name)
    for name in ['Can_Bus_Transmit', 'Can_Bus_Reset_Hardware', 'Can_Bus_Online']:
        if name.encode() not in symbols:
            raise RuntimeError('Missing expected silent implementation: '+name)
    assembly = subprocess.check_output([str(fromelf), '--text', '-c', str(image)])
    (out/'silent_functions.txt').write_bytes(assembly)
    identity = {'baseline':json.loads((ROOT/'baseline.json').read_text()), 'source_sha256':hashes,
                'artifacts':{name:sha(out/name) for name in ['H7_CAN_Silent.axf','H7_CAN_Silent.hex','H7_CAN_Silent.bin']},
                'absent_runtime_symbols':banned, 'board_written':False}
    (out/'build_identity.json').write_text(json.dumps(identity, indent=2)+'\n', encoding='utf-8')
    print('CAN silent static audit passed. Board has NOT been flashed.')
    print('HEX:', out/'H7_CAN_Silent.hex')


if __name__ == '__main__':
    main()
