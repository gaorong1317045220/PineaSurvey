import urllib.request, urllib.error, json
API = 'https://api.modelbest.cn/v1'
MODELS = ['MiniCPM-V-4.7-35B-A3B', 'MiniCPM-V-4.7-1B']
class NoRedirect(urllib.request.HTTPRedirectHandler):

    def redirect_request(self, *args, **kwargs):
        return None
def request(path, secret, data=None):
    req = urllib.request.Request(API + path, headers={'Authorization': 'Bearer ' + secret, 'Content-Type': 'application/json'}, data=None if data is None else json.dumps(data, ensure_ascii=False).encode('utf8'))
    with urllib.request.build_opener(NoRedirect()).open(req, timeout=100) as resp:
        return json.loads(resp.read(2000000))