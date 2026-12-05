"""生成一次性手机绑定码。只在有中转管理密钥的电脑上运行。"""
import argparse
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

import cv2


def main(args=None):
    profile = Path.home() / '.config/tuzibot/cloud-relay-prod.private.json'
    parser = argparse.ArgumentParser(description='生成兔车小程序绑定码')
    parser.add_argument('--profile', type=Path, default=profile)
    parser.add_argument('--output', type=Path, default=profile.with_name('phone-pairing.png'))
    options = parser.parse_args(args)
    config = json.loads(options.profile.read_text())
    relay = config['relay_url'].rstrip('/')
    parsed = urlsplit(relay)
    if parsed.scheme != 'https' or not parsed.hostname:
        parser.error('中转地址必须使用 HTTPS')
    request = Request(relay + '/v1/pair/issue', data=b'{}', headers={
        'Content-Type': 'application/json', 'X-Tuzibot-Operator': config['TUZIBOT_OPERATOR_KEY'],
    })
    with urlopen(request, timeout=8) as response:
        result = json.load(response)
    qr = cv2.QRCodeEncoder_create().encode(result['code'])
    qr = cv2.copyMakeBorder(qr, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
    qr = cv2.resize(qr, None, fx=12, fy=12, interpolation=cv2.INTER_NEAREST)
    ok, encoded = cv2.imencode('.png', qr)
    if not ok:
        raise RuntimeError('无法生成绑定码图片')
    output = options.output.expanduser()
    with NamedTemporaryFile(dir=output.parent, prefix='.tuzibot-pair-', delete=False) as file:
        file.write(encoded.tobytes())
    os.replace(file.name, output)
    print(f'绑定码已保存至 {output}，有效期 {result["expires_in"] // 60} 分钟')


if __name__ == '__main__':
    main()
