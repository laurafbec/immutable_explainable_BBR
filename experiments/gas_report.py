"""Informe de gas de las transacciones enviadas al contrato en Ganache.

Uso (despues de una grabacion):
    python3 gas_report.py --config ~/ros2_ws/install/tamper_proof_bag_recorder/share/tamper_proof_bag_recorder/config/blockchain_config.yaml \
        --from-block 3900 --out gas_grabacion1.csv

--from-block / --to-block: rango de bloques de la grabacion. Si no se indican,
se recorren todos los bloques de la cadena.
Mira el numero de bloque actual en la pestana "Blocks" de Ganache antes y
despues de grabar, o usa --last N para los N ultimos bloques.
"""
import argparse
import csv
import os

import yaml
from web3 import Web3


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--config', required=True, help='blockchain_config.yaml (el de install/, que tiene la direccion actual)')
    p.add_argument('--from-block', type=int, default=None)
    p.add_argument('--to-block', type=int, default=None)
    p.add_argument('--last', type=int, default=None, help='analizar solo los N ultimos bloques')
    p.add_argument('--out', default='gas_report.csv')
    a = p.parse_args()

    with open(os.path.expanduser(a.config)) as f:
        cfg = yaml.safe_load(f)

    w3 = Web3(Web3.HTTPProvider(cfg['ganache_url']))
    contract_address = Web3.to_checksum_address(cfg['contract_address'])
    contract = w3.eth.contract(address=contract_address, abi=cfg['contract_abi'])

    latest = w3.eth.block_number
    to_block = a.to_block if a.to_block is not None else latest
    if a.last is not None:
        from_block = max(0, to_block - a.last + 1)
    else:
        from_block = a.from_block if a.from_block is not None else 0

    rows = []
    for n in range(from_block, to_block + 1):
        block = w3.eth.get_block(n, full_transactions=True)
        for tx in block.transactions:
            if tx['to'] is None or Web3.to_checksum_address(tx['to']) != contract_address:
                continue
            receipt = w3.eth.get_transaction_receipt(tx['hash'])
            try:
                func, params = contract.decode_function_input(tx['input'])
                fname = func.fn_name
                n_hashes = len(next(iter(params.values()))) if fname == 'storeProofDocuments' else 1
            except Exception:
                fname, n_hashes = 'desconocida', 0
            rows.append({
                'block': n,
                'timestamp': block.timestamp,
                'tx_hash': tx['hash'].hex(),
                'function': fname,
                'n_checkpoints': n_hashes,
                'gas_used': receipt['gasUsed'],
                'gas_per_checkpoint': round(receipt['gasUsed'] / n_hashes, 1) if n_hashes else '',
            })

    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['block', 'timestamp', 'tx_hash', 'function', 'n_checkpoints', 'gas_used', 'gas_per_checkpoint'])
        w.writeheader()
        w.writerows(rows)

    store = [r for r in rows if r['function'] == 'storeProofDocuments']
    print(f"Bloques analizados: {from_block}-{to_block}")
    print(f"Transacciones al contrato: {len(rows)} (de almacenamiento: {len(store)})")
    if store:
        total_gas = sum(r['gas_used'] for r in store)
        total_cp = sum(r['n_checkpoints'] for r in store)
        print(f"Checkpoints anclados: {total_cp}")
        print(f"Gas total de almacenamiento: {total_gas}")
        print(f"Gas medio por transaccion: {total_gas / len(store):.0f}")
        print(f"Gas medio por checkpoint: {total_gas / total_cp:.0f}")
    print(f"Detalle por transaccion en: {a.out}")


if __name__ == '__main__':
    main()
