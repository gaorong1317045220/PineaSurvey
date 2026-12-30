"""One user-scoped Windows generic credential, shared by the two MAP desktop tools."""
try:
    import win32cred as cred
    from pywintypes import error as WinError
except ImportError:
    cred=None

NAME='RoomMeter/ModelBest/api.modelbest.cn/v1'
class StoreError(Exception):pass

def _require():
    if cred is None:raise StoreError('本机缺少 pywin32，无法使用 Windows 凭据管理器。')

def read():
    _require()
    try:blob=cred.CredRead(NAME,cred.CRED_TYPE_GENERIC,0)['CredentialBlob']
    except WinError as exc:
        if exc.winerror==1168:return ''
        raise StoreError('无法读取 Windows 凭据，请检查当前登录账号。') from None
    try:return blob.decode('utf-16-le') if isinstance(blob,bytes) else blob
    except UnicodeError:raise StoreError('本机凭据格式异常，请更换密钥。') from None

