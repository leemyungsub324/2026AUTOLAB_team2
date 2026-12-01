from pathlib import Path
import argparse
import hashlib
import urllib.request

URL='https://download.pytorch.org/models/resnet18-f37072fd.pth'
EXPECTED='f37072fd47e89c5e827621c5baffa7500819f7896bbacec160b1a16c560e07ec'


def run(target):
    target=Path(target)
    target.parent.mkdir(parents=True,exist_ok=True)
    if not target.exists():
        temporary=target.with_suffix(target.suffix+'.part')
        print('Downloading official ImageNet ResNet-18 weights',flush=True)
        with urllib.request.urlopen(URL,timeout=30) as response,temporary.open('wb') as output:
            while block:=response.read(1024*1024):output.write(block)
        if hashlib.sha256(temporary.read_bytes()).hexdigest()!=EXPECTED:
            raise ValueError('Downloaded checkpoint SHA256 mismatch; not installed')
        temporary.replace(target)
    digest=hashlib.sha256(target.read_bytes()).hexdigest()
    if digest!=EXPECTED:
        raise ValueError('Existing checkpoint SHA256 mismatch; choose a new output path')
    print(target,'bytes',target.stat().st_size,'sha256',digest)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description='Download and verify official ImageNet ResNet-18 weights')
    parser.add_argument('--out',default=Path(__file__).resolve().parent/'pretrained/resnet18-f37072fd.pth')
    run(parser.parse_args().out)
