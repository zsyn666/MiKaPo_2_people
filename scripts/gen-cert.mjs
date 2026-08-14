import selfsigned from "selfsigned";
import { writeFileSync, mkdirSync } from "fs";
import { join } from "path";

const certDir = join(".next", "cert");
mkdirSync(certDir, { recursive: true });

const attrs = [{ name: "commonName", value: "MiKaPo" }];
const pems = await selfsigned.generate(attrs, {
  days: 365,
  keySize: 2048,
  extensions: [
    {
      name: "subjectAltName",
      altNames: [
        { type: 4, value: "192.168.1.7" },
        { type: 4, value: "127.0.0.1" },
        { type: 2, value: "localhost" },
      ],
    },
  ],
});

console.log("pems keys:", Object.keys(pems));
console.log("pems.cert type:", typeof pems.cert, Buffer.isBuffer(pems.cert));
console.log("pems.private type:", typeof pems.private, Buffer.isBuffer(pems.private));

if (!pems.cert || !pems.private) {
  console.error("Missing cert or private key");
  process.exit(1);
}

writeFileSync(join(certDir, "cert.pem"), pems.cert);
writeFileSync(join(certDir, "key.pem"), pems.private);
console.log("Certificate generated:", join(certDir, "cert.pem"));
