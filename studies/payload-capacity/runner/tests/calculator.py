from playwright.sync_api import sync_playwright
from pathlib import Path
from shutil import which
import struct
with sync_playwright() as p:
    browser=p.chromium.launch(executable_path=which('chromium'),args=['--no-sandbox'])
    page=browser.new_page(viewport={'width':1120,'height':960})
    page.set_content(Path('calculator.html').read_text())
    assert page.inner_text('#value')=='408 g'
    page.select_option('#layout','center')
    assert page.inner_text('#value')=='1224 g'
    page.fill('#request','1224');assert page.inner_text('#result').startswith('Within')
    page.fill('#request','1225');assert page.inner_text('#result').startswith('Withhold')
    page.click('#demo')
    page.screenshot(path='build/demo.png',full_page=True)
    page.set_viewport_size({'width':375,'height':900})
    assert page.evaluate('document.documentElement.scrollWidth<=375')
    def upload(data):
        page.locator('#file').set_input_files({'name':'record.bin','mimeType':'application/octet-stream','buffer':data})
        page.wait_for_timeout(60)
    for buf in [struct.pack('<fBBB',.25,60,20,6),struct.pack('<fBB',float('nan'),60,20),b'ab',struct.pack('<fBB',.25,20,60)]:
        upload(buf);assert 'invalid' in page.inner_text('#result')
    for buf in [struct.pack('<fBBB',.25,60,20,5),struct.pack('<fBB',.25,60,20)]:
        upload(buf);assert 'Imported' in page.inner_text('#label')
        page.fill('#empty','2041');page.fill('#request','500')
        assert page.inner_text('#value')=='408 g'
        page.select_option('#layout','unknown')
        assert page.inner_text('#result').startswith('Withhold')
    browser.close()
print('Calculator checks passed for six- and seven-byte profiles, invalid uploads, unsupported conditions, masses and narrow screens.')
