#!/usr/bin/env python3
"""Phase B0 minimal drift checker for shared/contracts/wl_xrce_contract.json.

For every ci_drift_check.cr8_constants_to_verify entry: resolve the file label
(${PLATFORM_ROOT}/${PRODUCT_ROOT} interpolation), FAIL-CLOSED if the file is missing
(stale path) or the constant name is absent; numerically compare the pins that are
mechanically parseable (SESSION_KEY, UXR MTU, stream sizes/history, topic name).

Usage: check-wl-xrce-contract.py --product-root <wl-repo> [--platform-root <auto>]
"""
import argparse, json, os, re, sys

def die(msg): print(f"FAIL(wl-xrce-contract): {msg}"); sys.exit(1)

NUMERIC_PINS = {
    'SESSION_KEY': (r'#define\s+SESSION_KEY\s+0[xX]([0-9A-Fa-f]+)U?', lambda d, v: int(v, 16) == int(str(d['session']['key']), 16)),
    # In the Client CMakeLists the knob is UCLIENT_CUSTOM_TRANSPORT_MTU; the
    # UXR_CONFIG_* name only exists in the GENERATED config.h (config.h.in @subst@).
    'UXR_CONFIG_CUSTOM_TRANSPORT_MTU': (r'UCLIENT_CUSTOM_TRANSPORT_MTU\s+(\d+)', lambda d, v: int(v) == int(d['openamp']['custom_transport_mtu_bytes'])),
    'OUT_RELIABLE_BUF_SIZE': (r'#define\s+OUT_RELIABLE_BUF_SIZE\s+(\d+)U?', lambda d, v: int(v) == int(d['reliable_streams']['out_buf_bytes'])),
    'IN_RELIABLE_BUF_SIZE': (r'#define\s+IN_RELIABLE_BUF_SIZE\s+(\d+)U?', lambda d, v: int(v) == int(d['reliable_streams']['in_buf_bytes'])),
    'RELIABLE_HISTORY': (r'#define\s+RELIABLE_HISTORY\s+(\d+)U?', lambda d, v: int(v) == int(d['reliable_streams']['history'])),
    # Phase B2 pins (dds_product_config consumed by the platform session engine)
    'CR8_DDS_PRODUCT_CONFIG_VERSION': (r'#define\s+CR8_DDS_PRODUCT_CONFIG_VERSION\s+(\d+)u?', lambda d, v: int(v) == int(d['dds_product_config']['version'])),
    'UXRCE_EPT_DEST_ADDR': (r'#define\s+UXRCE_EPT_DEST_ADDR\s+0[xX]([0-9A-Fa-f]+)U?', lambda d, v: int(v, 16) == int(str(d['transport_policy']['uxrce_dest_addr']), 16)),
    'WL_DDS_ENTITY_COUNT': (r'#define\s+WL_DDS_ENTITY_COUNT\s+(\d+)[Uu]?', lambda d, v: int(v) == int(d['dds_product_config']['entity_count'])),
    'WL_DDS_DC_MAX_SAMPLES': (r'#define\s+WL_DDS_DC_MAX_SAMPLES\s+0[xX]([0-9A-Fa-f]+)U?', lambda d, v: int(v, 16) == int(d['dds_product_config']['delivery_control']['max_samples'])),
    'WL_DDS_DC_MAX_ELAPSED': (r'#define\s+WL_DDS_DC_MAX_ELAPSED\s+(\d+)[Uu]?', lambda d, v: int(v) == int(d['dds_product_config']['delivery_control']['max_elapsed_time'])),
    'WL_DDS_DC_MAX_BPS': (r'#define\s+WL_DDS_DC_MAX_BPS\s+(\d+)[Uu]?', lambda d, v: int(v) == int(d['dds_product_config']['delivery_control']['max_bytes_per_second'])),
    'WL_DDS_DC_MIN_PACE': (r'#define\s+WL_DDS_DC_MIN_PACE\s+(\d+)[Uu]?', lambda d, v: int(v) == int(d['dds_product_config']['delivery_control']['min_pace_period'])),
}

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--product-root', required=True)
    ap.add_argument('--platform-root', default=os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
    a = ap.parse_args()
    cpath = os.path.join(a.platform_root, 'shared/contracts/wl_xrce_contract.json')
    d = json.load(open(cpath))
    def find(o):
        if isinstance(o, dict):
            for k, v in o.items():
                if k == 'cr8_constants_to_verify': return v
                r = find(v)
                if r is not None: return r
        return None
    entries = find(d) or die('cr8_constants_to_verify missing')
    checked = 0
    for e in entries:
        name, label = e['name'], e['file']
        path = label.replace('${PLATFORM_ROOT}', a.platform_root).replace('${PRODUCT_ROOT}', a.product_root)
        if not os.path.isabs(path):
            path = os.path.join(a.product_root, path)
        if not os.path.isfile(path):
            die(f"STALE PATH for '{name}': {label} -> {path} (file missing)")
        text = open(path, errors='replace').read()
        search_name = 'UCLIENT_CUSTOM_TRANSPORT_MTU' if name == 'UXR_CONFIG_CUSTOM_TRANSPORT_MTU' else name
        ok = search_name in text
        if not ok:
            die(f"constant '{name}' NOT found in {path}")
        if name in NUMERIC_PINS:
            rex, cmp_fn = NUMERIC_PINS[name]
            m = re.search(rex, text)
            if not m: die(f"'{name}' present but value not parseable in {path}")
            if not cmp_fn(d, m.group(1)): die(f"'{name}' value {m.group(1)} != contract pin")
        checked += 1
    # B3: structural assert — the bench publisher QoS instruction must stay in the
    # contract (ros2-pub default VOLATILE silently no-ops
    # against the TRANSIENT_LOCAL reader; losing this note re-breaks manual benches).
    topics = None
    def find_topics(o):
        if isinstance(o, dict):
            for k, v in o.items():
                if k == 'topics' and isinstance(v, list): return v
                r = find_topics(v)
                if r is not None: return r
        return None
    topics = find_topics(d) or die('entities.topics missing')
    bq = topics[0].get('bench_publisher_qos') or die('bench_publisher_qos missing from topics[0] (B3 assert)')
    (bq.get('reliability') == 'reliable' and bq.get('durability') == 'transient_local') \
        or die(f"bench_publisher_qos must be reliable+transient_local, got {bq}")
    print(f"PASS(wl-xrce-contract): {checked} pins verified (paths live, names present, numeric pins equal) + bench_publisher_qos asserted")

if __name__ == '__main__':
    main()
