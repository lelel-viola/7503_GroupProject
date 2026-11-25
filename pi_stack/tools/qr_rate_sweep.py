import io
import os

P = os.path.expanduser('~/7503_GroupProject/pi_stack/tools/qr_rate.py')
s = io.open(P, encoding='utf-8').read()
s = s.replace("self.ok = {320: 0, 640: 0}", "self.ok = {W: 0 for W in WIDTHS}")
s = s.replace("self.t = {320: 0.0, 640: 0.0}", "self.t = {W: 0.0 for W in WIDTHS}")
s = s.replace("for w in (320, 640):", "for w in WIDTHS:")
s = s.replace("if w == 640 and corners is not None:", "if w == WIDTHS[0] and corners is not None:")
s = s.replace("from qr_scanner.decoder import decode_qr_ex  # noqa: E402",
              "from qr_scanner.decoder import decode_qr_ex  # noqa: E402\n\n"
              "WIDTHS = (320, 400, 480, 640)")
io.open(P, 'w', encoding='utf-8', newline='\n').write(s)
import ast
ast.parse(s)
print('qr_rate.py now sweeps', '320/400/480/640')
