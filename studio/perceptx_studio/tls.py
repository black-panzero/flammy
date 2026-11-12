"""Studio's own certificates, so the phone can open Studio on a secure address (https / wss).

iOS only gives a web page the motion sensors, camera, microphone, location and screen wake lock on https.
Studio is a LAN app with no public name, so it makes its own small certificate authority once
(`data/shared/tls/ca.crt`, never leaves this PC except as the public certificate the phone installs from
`/ca.crt`) and signs a server certificate for this PC's LAN addresses. The server certificate is renewed
when an address changes or it is about to expire; the CA stays, so the phone trusts it once.
"""
from __future__ import annotations

import datetime as dt
import ipaddress
import os
import socket
import ssl
from pathlib import Path
from typing import Any, Dict, List

CA_DAYS = 3650
SERVER_DAYS = 390          # iOS refuses server certificates valid for more than 398 days
RENEW_BEFORE_DAYS = 30


def _write_private(path: Path, data: bytes) -> None:
    fd = os.open(str(path), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "wb") as f:
        f.write(data)


def ensure(folder: Path, addresses: List[str]) -> Dict[str, Any]:
    """Make (or reuse) the CA and a server certificate for `addresses` + localhost. Returns the file paths."""
    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID

    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    ca_key_p, ca_p, key_p, cert_p = (folder / n for n in ("ca.key", "ca.crt", "server.key", "server.crt"))
    now = dt.datetime.utcnow()
    pem = serialization.Encoding.PEM

    def key_bytes(k: Any) -> bytes:
        return k.private_bytes(pem, serialization.PrivateFormat.PKCS8, serialization.NoEncryption())

    if ca_key_p.is_file() and ca_p.is_file():
        ca_key = serialization.load_pem_private_key(ca_key_p.read_bytes(), None)
        ca = x509.load_pem_x509_certificate(ca_p.read_bytes())
    else:
        ca_key = ec.generate_private_key(ec.SECP256R1())
        name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, f"Perceptx Studio ({socket.gethostname()})"),
                          x509.NameAttribute(NameOID.ORGANIZATION_NAME, "Perceptx Studio local")])
        ca = (x509.CertificateBuilder().subject_name(name).issuer_name(name).public_key(ca_key.public_key())
              .serial_number(x509.random_serial_number()).not_valid_before(now - dt.timedelta(days=1))
              .not_valid_after(now + dt.timedelta(days=CA_DAYS))
              .add_extension(x509.BasicConstraints(ca=True, path_length=0), critical=True)
              .add_extension(x509.KeyUsage(digital_signature=True, key_cert_sign=True, crl_sign=True,
                                           content_commitment=False, key_encipherment=False, data_encipherment=False,
                                           key_agreement=False, encipher_only=False, decipher_only=False), critical=True)
              .add_extension(x509.SubjectKeyIdentifier.from_public_key(ca_key.public_key()), critical=False)
              .sign(ca_key, hashes.SHA256()))
        _write_private(ca_key_p, key_bytes(ca_key))
        ca_p.write_bytes(ca.public_bytes(pem))

    ips = sorted({a for a in addresses if a} | {"127.0.0.1"})
    names = sorted({socket.gethostname(), "localhost"})
    want = set(ips) | set(names)
    fresh = False
    if key_p.is_file() and cert_p.is_file():
        try:
            cert = x509.load_pem_x509_certificate(cert_p.read_bytes())
            san = cert.extensions.get_extension_for_class(x509.SubjectAlternativeName).value
            have = {str(i) for i in san.get_values_for_type(x509.IPAddress)} | set(san.get_values_for_type(x509.DNSName))
            cert.verify_directly_issued_by(ca) if hasattr(cert, "verify_directly_issued_by") else None
            fresh = (want <= have and cert.issuer == ca.subject
                     and cert.not_valid_after - now > dt.timedelta(days=RENEW_BEFORE_DAYS))
        except Exception:
            fresh = False
    if not fresh:
        key = ec.generate_private_key(ec.SECP256R1())
        alt = [x509.DNSName(n) for n in names] + [x509.IPAddress(ipaddress.ip_address(i)) for i in ips]
        cert = (x509.CertificateBuilder()
                .subject_name(x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "Perceptx Studio")]))
                .issuer_name(ca.subject).public_key(key.public_key())
                .serial_number(x509.random_serial_number()).not_valid_before(now - dt.timedelta(days=1))
                .not_valid_after(now + dt.timedelta(days=SERVER_DAYS))
                .add_extension(x509.SubjectAlternativeName(alt), critical=False)
                .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
                .add_extension(x509.KeyUsage(digital_signature=True, key_cert_sign=False, crl_sign=False,
                                             content_commitment=False, key_encipherment=False, data_encipherment=False,
                                             key_agreement=True, encipher_only=False, decipher_only=False), critical=True)
                .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]), critical=False)
                .add_extension(x509.AuthorityKeyIdentifier.from_issuer_public_key(ca_key.public_key()), critical=False)
                .sign(ca_key, hashes.SHA256()))
        _write_private(key_p, key_bytes(key))
        cert_p.write_bytes(cert.public_bytes(pem))
    return {"ca": ca_p, "cert": cert_p, "key": key_p, "addresses": ips, "renewed": not fresh}


def server_context(cert: Path, key: Path) -> ssl.SSLContext:
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    ctx.load_cert_chain(str(cert), str(key))
    return ctx
