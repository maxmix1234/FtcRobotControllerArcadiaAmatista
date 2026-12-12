#!/usr/bin/env python3
"""Lee un CSV de /sdcard/FIRST/arcadia_logs y dice qué hizo cada rueda.

Uso:  python3 analizar_log.py arcadia_logs/auto_izquierda_20261212_103000.csv
"""
import csv
import sys

RUEDAS = ["FL", "FR", "BL", "BR"]


def main(path):
    filas, notas = [], []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            fase = r.get("fase") or ""
            if fase.startswith("NOTA"):
                notas.append(fase)
            else:
                filas.append(r)
    for n in notas:
        print(n)
    fases = sorted({r["fase"] for r in filas} - {"INIT", "QUIETO"})
    for fase in fases:
        rs = [r for r in filas if r["fase"] == fase]
        dur = float(rs[-1]["t_s"]) - float(rs[0]["t_s"])
        print(f"\n== {fase}: {len(rs)} filas, {dur:.2f} s")
        for w in RUEDAS:
            mand = max(abs(float(r[f"mandado_{w}"])) for r in rs)
            amp = max(float(r[f"amperes_{w}"]) for r in rs)
            enc = int(rs[-1][f"encoder_{w}"]) - int(rs[0][f"encoder_{w}"])
            if mand < 0.02:
                veredicto = "no se le mandó potencia"
            elif amp < 0.10:
                veredicto = "SIN CORRIENTE: cable de poder, puerto o nombre en la configuración"
            elif enc == 0:
                veredicto = "tiene corriente; encoder sin cambio (sin cable de encoder o trabada)"
            else:
                veredicto = "ok"
            print(f"  {w}: mandado {mand:.2f}  max {amp:.2f} A  encoder {enc:+d}  -> {veredicto}")
        h = [float(r["heading_deg"]) for r in rs if r["heading_deg"] not in ("", "NaN")]
        if h:
            print(f"  heading: {h[0]:.1f} -> {h[-1]:.1f} grados (sube = contra reloj)")
        v = [float(r["bateria_v"]) for r in rs]
        print(f"  batería: {max(v):.2f} -> mínimo {min(v):.2f} V")


if __name__ == "__main__":
    main(sys.argv[1])
