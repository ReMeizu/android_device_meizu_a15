#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Static verifier for ReMeizu Android 15 service wiring, SELinux, ueventd, audio, and VINTF."""
from fnmatch import fnmatch
from pathlib import Path
import re
import unittest
import xml.etree.ElementTree as ET

from families import BOARDS, ROOT, evaluate

COMMON = ROOT / "common"
SEPOLICY = COMMON / "sepolicy"
HAL_DIR = ROOT / "hardware/remeizu"

# AOSP system/sepolicy/build/soong/selinux_contexts.go (shipping API >= R)
ALLOWED_VENDOR_PROP_PREFIXES = (
    "ctl.odm.",
    "ctl.vendor.",
    "ctl.start$odm.",
    "ctl.start$vendor.",
    "ctl.stop$odm.",
    "ctl.stop$vendor.",
    "init.svc.odm.",
    "init.svc.vendor.",
    "ro.boot.",
    "ro.hardware.",
    "ro.odm.",
    "ro.vendor.",
    "odm.",
    "persist.odm.",
    "persist.vendor.",
    "vendor.",
)
ALLOWED_VENDOR_PROP_CTX_PREFIXES = ("vendor_", "odm_")


def strip_comments(text):
    lines = []
    for line in text.splitlines():
        code = line.split("#", 1)[0].strip()
        if code:
            lines.append(code)
    return lines


def parse_file_contexts(path):
    entries = []
    for line in strip_comments(path.read_text()):
        parts = line.split()
        # Optional file-type qualifier (-d, -f, -c, --, etc.)
        if len(parts) == 2:
            pattern, ctx = parts
        elif len(parts) == 3:
            pattern, _, ctx = parts
        else:
            raise AssertionError(f"Malformed file_contexts line: {line}")
        m = re.fullmatch(r"u:object_r:([a-z0-9_]+):s0", ctx)
        if not m:
            raise AssertionError(f"Malformed SELinux context: {ctx}")
        entries.append((pattern, m.group(1)))
    return entries


def parse_property_contexts(path):
    entries = []
    for line in strip_comments(path.read_text()):
        m = re.match(r"^(\S+)\s+u:object_r:([a-z0-9_]+):s0(?:\s+.*)?$", line)
        if not m:
            raise AssertionError(f"Malformed property_contexts line: {line}")
        entries.append((m.group(1), m.group(2)))
    return entries


def parse_type_declarations(sepolicy_dir):
    types = {}
    for te in sorted(sepolicy_dir.glob("*.te")):
        for line in strip_comments(te.read_text()):
            m = re.match(r"^type\s+([a-z0-9_]+)\s*,\s*([^;]+);", line)
            if m:
                attrs = {a.strip() for a in m.group(2).split(",")}
                types[m.group(1)] = attrs
    return types


def parse_android_bp_modules(path):
    text = path.read_text()
    modules = {}
    duplicates = []
    for m in re.finditer(r"(cc_binary|cc_library_shared)\s*\{([^}]*)\}", text, re.S):
        kind, body = m.group(1), m.group(2)
        name_m = re.search(r'name:\s*"([^"]+)"', body)
        if not name_m:
            continue
        name = name_m.group(1)
        if name in modules:
            duplicates.append(name)
        srcs = re.findall(r'"([^"]+\.c)"', body)
        vintf_m = re.search(r"vintf_fragments:\s*\[([^\]]*)\]", body, re.S)
        vintf_frags = re.findall(r'"([^"]+)"', vintf_m.group(1)) if vintf_m else []
        modules[name] = {"kind": kind, "srcs": srcs, "vintf_fragments": vintf_frags}
    if duplicates:
        raise AssertionError(f"Duplicate Android.bp module names: {duplicates}")
    return modules


def collect_vintf_hal_keys(xml_path):
    """Parse a VINTF manifest/fragment XML and return list of (format, name, fqname_or_iface) keys."""
    root = ET.parse(xml_path).getroot()
    if root.tag != "manifest":
        raise AssertionError(f"{xml_path}: expected <manifest> root, got <{root.tag}>")
    keys = []
    for hal in root.findall("./hal"):
        fmt = hal.attrib.get("format", "hidl")
        name = (hal.findtext("./name") or "").strip()
        if not name:
            raise AssertionError(f"{xml_path}: <hal> missing <name>")
        fqnames = [el.text.strip() for el in hal.findall("./fqname") if el.text and el.text.strip()]
        ifaces = []
        for iface in hal.findall("./interface"):
            iname = (iface.findtext("./name") or "").strip()
            instances = [el.text.strip() for el in iface.findall("./instance") if el.text and el.text.strip()]
            for inst in instances or ["default"]:
                ifaces.append(f"{iname}/{inst}")
        for entry in fqnames + ifaces:
            keys.append((fmt, name, entry))
        if not fqnames and not ifaces:
            version = (hal.findtext("./version") or "").strip()
            keys.append((fmt, name, version))
    return keys


def parse_init_rc(path):
    services = {}
    mkdirs = []
    starts = []
    cur_svc = None
    for raw in path.read_text().splitlines():
        line = raw.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        if not raw[0].isspace():
            cur_svc = None
            parts = line.split()
            if parts[0] == "service":
                name = parts[1]
                binary = parts[2]
                args = parts[3:]
                services[name] = {"binary": binary, "args": args, "options": []}
                cur_svc = name
        else:
            parts = line.strip().split()
            if cur_svc is not None:
                services[cur_svc]["options"].append(parts)
            elif parts[0] == "mkdir":
                mkdirs.append(parts[1])
            elif parts[0] == "start":
                starts.append(parts[1])
    return services, mkdirs, starts


def match_file_context(entries, target_path):
    matches = []
    for pattern, ctx_type in entries:
        if re.fullmatch(pattern, target_path):
            matches.append((pattern, ctx_type))
    return matches


def match_property_context(entries, prop_name):
    best = None
    for prefix, ctx_type in entries:
        if prop_name == prefix or prop_name.startswith(prefix):
            if best is None or len(prefix) > len(best[0]):
                best = (prefix, ctx_type)
    return best


class A15ServiceWiringTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.board_vars = {board: evaluate(ROOT, board) for board in BOARDS}
        cls.bp_modules = parse_android_bp_modules(HAL_DIR / "Android.bp")
        cls.services, cls.init_mkdirs, cls.init_starts = parse_init_rc(COMMON / "init.remeizu.rc")
        cls.file_contexts = parse_file_contexts(SEPOLICY / "file_contexts")
        cls.prop_contexts = parse_property_contexts(SEPOLICY / "property_contexts")
        cls.sepolicy_types = parse_type_declarations(SEPOLICY)
        cls.te_texts = {
            te.name: "\n".join(strip_comments(te.read_text()))
            for te in sorted(SEPOLICY.glob("*.te"))
        }

    def test_init_services_match_android_bp_and_packages(self):
        self.assertTrue(self.services, "init.remeizu.rc must declare vendor services")
        for svc_name, svc in self.services.items():
            binary = svc["binary"]
            self.assertTrue(
                binary.startswith("/vendor/bin/"),
                f"{svc_name}: expected /vendor/bin/ path, got {binary}",
            )
            target = Path(binary).name
            self.assertIn(target, self.bp_modules, f"{svc_name}: missing in hardware/remeizu/Android.bp")
            self.assertEqual(self.bp_modules[target]["kind"], "cc_binary")
            for board, v in self.board_vars.items():
                packages = set(v["PRODUCT_PACKAGES"].split())
                self.assertIn(target, packages, f"{board}: {target} missing from PRODUCT_PACKAGES")

        # Every Android.bp module must have existing C sources and be in PRODUCT_PACKAGES
        for mod_name, info in self.bp_modules.items():
            self.assertTrue(info["srcs"], f"{mod_name}: has no sources")
            for src in info["srcs"]:
                self.assertTrue((HAL_DIR / src).is_file(), f"{mod_name}: missing source {src}")
            for board, v in self.board_vars.items():
                packages = set(v["PRODUCT_PACKAGES"].split())
                self.assertIn(mod_name, packages, f"{board}: {mod_name} missing from PRODUCT_PACKAGES")

        # Every `start <svc>` in init.remeizu.rc must reference a declared service
        for started in self.init_starts:
            self.assertIn(started, self.services)

        # Verify daemon CLI flags match C argument parsers (fs_parse_cli_args accepts -m <0|1|2|4> or positional)
        fsd = self.services["remeizu_ccci_fsd"]
        self.assertIn(fsd["args"], (["-m", "0"], ["0"]), f"unexpected remeizu_ccci_fsd args: {fsd['args']}")

        connsys = self.services["remeizu_connsys_init"]
        opt_names = {opt[0] for opt in connsys["options"]}
        self.assertEqual("-1" in connsys["args"], "oneshot" in opt_names)
        self.assertNotIn("capabilities", opt_names, "remeizu_connsys_init uses no network capabilities")

    def test_services_have_sepolicy_exec_context_and_domain_transition(self):
        for svc_name, svc in self.services.items():
            binary = svc["binary"]
            matches = match_file_context(self.file_contexts, binary)
            self.assertEqual(
                len(matches), 1, f"{binary}: expected 1 file_contexts match, got {matches}"
            )
            exec_type = matches[0][1]
            self.assertTrue(exec_type.endswith("_exec"), f"{binary}: context {exec_type} must end with _exec")
            domain = exec_type[: -len("_exec")]

            self.assertIn(domain, self.sepolicy_types)
            self.assertIn("domain", self.sepolicy_types[domain])
            self.assertIn(exec_type, self.sepolicy_types)
            self.assertTrue(
                {"exec_type", "vendor_file_type", "file_type"}.issubset(self.sepolicy_types[exec_type])
            )

            te_file = f"{domain}.te"
            self.assertIn(te_file, self.te_texts, f"Missing {te_file} for service {svc_name}")
            self.assertRegex(
                self.te_texts[te_file],
                rf"\binit_daemon_domain\({re.escape(domain)}\)",
            )

    def test_dev_nodes_covered_by_ueventd_and_sepolicy(self):
        ueventd_patterns = [
            line.split()[0] for line in strip_comments((COMMON / "ueventd.remeizu.rc").read_text())
        ]

        # Extract device nodes referenced in daemon/HAL sources
        connsys_c = (HAL_DIR / "remeizu_connsys_init.c").read_text()
        connsys_h = (HAL_DIR / "remeizu_connsys_proto.h").read_text()
        fsd_c = (HAL_DIR / "remeizu_ccci_fsd.c").read_text()
        gnss_c = (HAL_DIR / "gnss_stp_remeizu.c").read_text()
        ril_c = (HAL_DIR / "remeizu_at_ril.c").read_text()

        connsys_nodes = {"/dev/wmtdetect", "/dev/stpwmt", "/dev/wmtWifi", "/dev/stpbt", "/dev/stpgps", "/dev/gps"}
        ccci_nodes = {"/dev/ccci_fs", "/dev/ccci2_fs", "/dev/ccci3_fs", "/dev/ccci5_fs", "/dev/ttyC0"}

        # Sanity-check that our expected node sets actually appear in the C sources
        self.assertIn('"/dev/wmtdetect"', connsys_c)
        self.assertIn('"/dev/stpwmt"', connsys_c)
        for sub in ("wmtWifi", "stpbt", "stpgps"):
            self.assertIn(f"%s/{sub}", connsys_h)
        self.assertIn('"/dev/gps"', gnss_c)
        for node in ("/dev/ccci_fs", "/dev/ccci2_fs", "/dev/ccci3_fs", "/dev/ccci5_fs"):
            self.assertIn(f'"{node}"', fsd_c)
        self.assertIn('"/dev/ttyC0"', ril_c)

        for node in sorted(connsys_nodes | ccci_nodes):
            self.assertTrue(
                any(fnmatch(node, pat) for pat in ueventd_patterns),
                f"{node}: missing from ueventd.remeizu.rc",
            )
            matches = match_file_context(self.file_contexts, node)
            self.assertEqual(len(matches), 1, f"{node}: expected 1 file_contexts match, got {matches}")
            dev_type = matches[0][1]
            self.assertIn(dev_type, self.sepolicy_types, f"{dev_type}: undeclared in sepolicy")
            self.assertIn("dev_type", self.sepolicy_types[dev_type])

        # Verify owning daemon .te grants chr_file rw_file_perms
        self.assertRegex(
            self.te_texts["remeizu_connsys_init.te"],
            r"\ballow\s+remeizu_connsys_init\s+remeizu_connsys_device:chr_file\s+rw_file_perms;",
        )
        self.assertRegex(
            self.te_texts["remeizu_ccci_fsd.te"],
            r"\ballow\s+remeizu_ccci_fsd\s+remeizu_ccci_device:chr_file\s+rw_file_perms;",
        )

        # Standard kernel subsystem nodes used by HALs must also match ueventd.remeizu.rc
        for hal_node in (
            "/dev/dri/card0",
            "/dev/dri/renderD128",
            "/dev/snd/controlC0",
            "/dev/snd/pcmC0D0p",
            "/dev/snd/pcmC0D1c",
            "/dev/snd/pcmC0D3c",
            "/dev/snd/pcmC0D8p",
            "/dev/video0",
            "/dev/media0",
            "/dev/iio:device0",
            "/dev/input/event0",
        ):
            self.assertTrue(
                any(fnmatch(hal_node, pat) for pat in ueventd_patterns),
                f"{hal_node}: missing from ueventd.remeizu.rc",
            )

    def test_data_paths_have_valid_selinux_contexts_and_rules(self):
        # Collect /data/* paths from both init.remeizu.rc and remeizu_ccci_fsd.c
        fsd_c = (HAL_DIR / "remeizu_ccci_fsd.c").read_text()
        fsd_data_paths = set(re.findall(r'"(/data/[a-zA-Z0-9_./-]+)"', fsd_c))
        self.assertTrue(
            {"/data/nvram", "/data/nvram/md_cmn", "/data/nvram/md", "/data/nvcfg", "/data/md3"}.issubset(
                fsd_data_paths
            )
        )

        # Every top-level /data/* directory created by ccci_fsd must be pre-created in init.remeizu.rc
        # so ccci_fsd never needs write access to /data root (system_data_root_file).
        for root_dir in ("/data/nvram", "/data/nvram/md_cmn", "/data/nvram/md", "/data/nvcfg", "/data/md3"):
            self.assertIn(root_dir, self.init_mkdirs, f"{root_dir}: must be created in init.remeizu.rc")

        # AOSP vendor/file_contexts already labels /data/vendor/wifi/wpa(/.*)? (wpa_data_file)
        # and /data/vendor(/.*)? (vendor_data_file); all ReMeizu-owned /data paths must be labeled here.
        all_data_paths = set(self.init_mkdirs) | fsd_data_paths
        for path in sorted(all_data_paths):
            if path == "/data/vendor/wifi" or path.startswith("/data/vendor/wifi/"):
                continue
            matches = match_file_context(self.file_contexts, path)
            self.assertEqual(len(matches), 1, f"{path}: expected 1 file_contexts match, got {matches}")
            ctx_type = matches[0][1]
            attrs = self.sepolicy_types.get(ctx_type, set())
            self.assertTrue({"file_type", "data_file_type"}.issubset(attrs), f"{ctx_type}: bad attrs {attrs}")

            # Enforce AOSP sepolicy_tests::TestCoreDataTypeViolations
            if path.startswith(("/data/vendor/", "/data/vendor_ce/", "/data/vendor_de/")):
                self.assertNotIn(
                    "core_data_file_type",
                    attrs,
                    f"{path} ({ctx_type}) under /data/vendor MUST NOT have core_data_file_type",
                )
            else:
                self.assertIn(
                    "core_data_file_type",
                    attrs,
                    f"{path} ({ctx_type}) outside /data/vendor MUST have core_data_file_type",
                )

        # Verify ccci_fsd and vendor_init allow rules and Treble transitional attribute
        fsd_te = self.te_texts["remeizu_ccci_fsd.te"]
        self.assertRegex(fsd_te, r"\btypeattribute\s+remeizu_ccci_fsd\s+data_between_core_and_vendor_violators;")
        for dtype in ("remeizu_nvram_data_file", "remeizu_vendor_data_file"):
            self.assertRegex(fsd_te, rf"\ballow\s+remeizu_ccci_fsd\s+{dtype}:dir\s+create_dir_perms;")
            self.assertRegex(fsd_te, rf"\ballow\s+remeizu_ccci_fsd\s+{dtype}:file\s+create_file_perms;")

        vinit_te = self.te_texts["vendor_init.te"]
        self.assertRegex(vinit_te, r"\btypeattribute\s+vendor_init\s+data_between_core_and_vendor_violators;")
        self.assertRegex(vinit_te, r"\ballow\s+vendor_init\s+remeizu_nvram_data_file:dir\b")

        # Verify connsys_init can scan /vendor/firmware (vendor_file:dir)
        connsys_te = self.te_texts["remeizu_connsys_init.te"]
        self.assertRegex(connsys_te, r"\ballow\s+remeizu_connsys_init\s+vendor_file:dir\s+r_dir_perms;")

    def test_vendor_properties_namespace_and_selinux_rules(self):
        prop_te = self.te_texts["property.te"]
        declared_props = set(
            re.findall(r"\bvendor_(?:internal|restricted|public)_prop\(([a-z0-9_]+)\)", prop_te)
        )
        self.assertTrue(declared_props, "property.te must declare vendor property types")

        # Enforce AOSP check_prop_prefix --strict rules (shipping API >= 30 / R)
        self.assertTrue(self.prop_contexts, "property_contexts must not be empty")
        for prop_prefix, ctx_type in self.prop_contexts:
            self.assertTrue(
                prop_prefix.startswith(ALLOWED_VENDOR_PROP_PREFIXES),
                f"{prop_prefix}: forbidden non-vendor prefix in vendor property_contexts",
            )
            self.assertTrue(
                ctx_type.startswith(ALLOWED_VENDOR_PROP_CTX_PREFIXES),
                f"{ctx_type}: vendor property context must start with vendor_ or odm_",
            )
            self.assertIn(ctx_type, declared_props, f"{ctx_type}: missing declaration in property.te")

        # Every vendor-namespaced property written in remeizu_connsys_proto.h must match + have set_prop
        proto_h = (HAL_DIR / "remeizu_connsys_proto.h").read_text()
        all_connsys_props = re.findall(r'#define\s+CONNSYS_PROP_\w+\s+"([^"]+)"', proto_h)
        vendor_connsys_props = [p for p in all_connsys_props if p.startswith(ALLOWED_VENDOR_PROP_PREFIXES)]
        self.assertEqual(
            set(vendor_connsys_props),
            {"persist.vendor.connsys.chipid", "vendor.connsys.driver.ready"},
        )

        connsys_te = self.te_texts["remeizu_connsys_init.te"]
        for prop in vendor_connsys_props:
            matched = match_property_context(self.prop_contexts, prop)
            self.assertIsNotNone(matched, f"{prop}: no matching entry in property_contexts")
            ctx_type = matched[1]
            self.assertRegex(
                connsys_te,
                rf"\bset_prop\(\s*remeizu_connsys_init\s*,\s*{re.escape(ctx_type)}\s*\)",
            )

        # Every ro.vendor.remeizu.* property in device-common.mk must match property_contexts
        for board, v in self.board_vars.items():
            for entry in v["PRODUCT_VENDOR_PROPERTIES"].split():
                key = entry.split("=", 1)[0]
                if key.startswith("ro.vendor.remeizu."):
                    self.assertIsNotNone(
                        match_property_context(self.prop_contexts, key),
                        f"{board}: {key} unmatched in property_contexts",
                    )

    def test_no_forbidden_sepolicy_rules(self):
        forbidden_patterns = [
            (r"\b(?:allow|set_prop)\b[^;\n]*\bdefault_prop\b", "forbidden default_prop rule"),
            (r"\b(?:allow|set_prop)\b[^;\n]*\bsystem_prop\b", "forbidden system_prop rule"),
            (r"\b(?:allow|set_prop)\b[^;\n]*\bvendor_default_prop\b", "forbidden vendor_default_prop rule"),
            (r"\ballow\b[^;\n]*\bsystem_data_file\b", "forbidden system_data_file rule"),
            (r"\ballow\b[^;\n]*\bsystem_data_root_file\b", "forbidden system_data_root_file rule"),
            (r"^\s*permissive\s+", "forbidden permissive domain statement"),
            (r"\bdac_override\b", "avoid dac_override in vendor sepolicy"),
        ]
        for filename, text in self.te_texts.items():
            for pattern, reason in forbidden_patterns:
                self.assertNotRegex(text, pattern, f"{filename}: {reason}")

    def test_product_copy_files_local_sources_exist_and_unique_destinations(self):
        for board, v in self.board_vars.items():
            with self.subTest(board=board):
                copies = v["PRODUCT_COPY_FILES"].split()
                seen_dst = set()
                for entry in copies:
                    src, sep, dst = entry.partition(":")
                    self.assertEqual(sep, ":", f"Malformed PRODUCT_COPY_FILES entry: {entry}")
                    self.assertNotIn(dst, seen_dst, f"Duplicate PRODUCT_COPY_FILES destination: {dst}")
                    seen_dst.add(dst)
                    if src.startswith("device/meizu/"):
                        rel = src[len("device/meizu/"):]
                        self.assertTrue((ROOT / rel).is_file(), f"Missing local source file: {src}")
                self.assertIn(
                    "device/meizu/common/audio/audio_policy_configuration.xml:vendor/etc/audio_policy_configuration.xml",
                    copies,
                )

    def test_vintf_and_audio_policy_xml_validity(self):
        # Validate every XML file under common/
        xml_files = sorted(COMMON.rglob("*.xml"))
        self.assertIn(COMMON / "vintf/manifest.xml", xml_files)
        self.assertIn(COMMON / "audio/audio_policy_configuration.xml", xml_files)
        for xml_path in xml_files:
            ET.parse(xml_path)

        # VINTF manifest checks
        manifest = ET.parse(COMMON / "vintf/manifest.xml").getroot()
        self.assertEqual(manifest.tag, "manifest")
        self.assertEqual(manifest.attrib.get("version"), "1.0")
        self.assertEqual(manifest.attrib.get("type"), "device")
        self.assertEqual(manifest.attrib.get("target-level"), "8")

        for board, v in self.board_vars.items():
            with self.subTest(board=board):
                self.assertEqual(v["PRODUCT_SHIPPING_API_LEVEL"], "34")
                self.assertIn("device/meizu/common/vintf/manifest.xml", v["DEVICE_MANIFEST_FILE"].split())
                self.assertIn("device/meizu/common/sepolicy", v["BOARD_VENDOR_SEPOLICY_DIRS"].split())
                self.assertEqual(v["USE_XML_AUDIO_POLICY_CONF"], "1")

        # Audio policy XML internal consistency + XInclude targets present in PRODUCT_COPY_FILES
        audio_root = ET.parse(COMMON / "audio/audio_policy_configuration.xml").getroot()
        self.assertEqual(audio_root.tag, "audioPolicyConfiguration")
        self.assertEqual(audio_root.attrib.get("version"), "1.0")

        xi_ns = "{http://www.w3.org/2001/XInclude}include"
        includes = [el.attrib["href"] for el in audio_root.iter(xi_ns)]
        self.assertTrue(includes, "audio_policy_configuration.xml should include volume/module configs")

        sample_copies = {
            entry.partition(":")[2]
            for entry in next(iter(self.board_vars.values()))["PRODUCT_COPY_FILES"].split()
        }
        for href in includes:
            self.assertIn(
                f"vendor/etc/{href}",
                sample_copies,
                f"XInclude href '{href}' not installed to vendor/etc/ in PRODUCT_COPY_FILES",
            )

        primary = audio_root.find("./modules/module[@name='primary']")
        self.assertIsNotNone(primary)
        self.assertEqual(primary.attrib.get("halVersion"), "3.0")

        device_ports = {dp.attrib["tagName"] for dp in primary.findall("./devicePorts/devicePort")}
        mix_ports = {mp.attrib["name"] for mp in primary.findall("./mixPorts/mixPort")}
        all_ports = device_ports | mix_ports

        default_out = primary.findtext("./defaultOutputDevice")
        self.assertIn(default_out, device_ports)
        for item in primary.findall("./attachedDevices/item"):
            self.assertIn(item.text, device_ports)
        for route in primary.findall("./routes/route"):
            self.assertIn(route.attrib["sink"], all_ports)
            for src in route.attrib["sources"].split(","):
                self.assertIn(src.strip(), all_ports)

    def test_vintf_zero_duplicates_and_no_fabricated_hals(self):
        # Collect every VINTF manifest & vintf_fragment declared in the tree
        vintf_files = [COMMON / "vintf/manifest.xml"]
        for mod_name, info in self.bp_modules.items():
            for frag in info["vintf_fragments"]:
                frag_path = HAL_DIR / frag
                self.assertTrue(
                    frag_path.is_file(),
                    f"{mod_name}: missing vintf_fragment file {frag}",
                )
                vintf_files.append(frag_path)

        # Ensure every XML under hardware/ is also well-formed
        for xml_path in sorted(HAL_DIR.rglob("*.xml")):
            ET.parse(xml_path)
            if xml_path not in vintf_files:
                vintf_files.append(xml_path)

        # Verify zero duplicate (format, name, fqname/interface) HAL declarations
        seen = {}
        for vfile in vintf_files:
            for key in collect_vintf_hal_keys(vfile):
                self.assertNotIn(
                    key,
                    seen,
                    f"Duplicate VINTF HAL declaration {key} in {vfile} (already in {seen.get(key)})",
                )
                seen[key] = vfile

        # Verify AOSP/APEX Binder HALs supplied via PRODUCT_PACKAGES are not duplicated here
        aosp_supplied_hals = {
            "android.hardware.graphics.allocator",
            "android.hardware.graphics.composer3",
            "android.hardware.health",
            "android.hardware.light",
            "android.hardware.power",
            "android.hardware.thermal",
            "android.hardware.usb",
            "android.hardware.vibrator",
            "android.hardware.gatekeeper",
            "android.hardware.security.keymint",
            "android.hardware.wifi.supplicant",
            "android.hardware.wifi.hostapd",
        }
        for fmt, name, _ in seen:
            self.assertNotIn(
                name,
                aosp_supplied_hals,
                f"VINTF HAL {fmt}:{name} duplicates an AOSP/APEX package vintf_fragment",
            )

        # Verify hardware/remeizu/ modules are all init daemons or libhardware/RIL .so plugins
        # (none registers a Binder/HIDL/AIDL service directly)
        self.assertEqual(len(self.bp_modules), 10)
        for mod_name, info in self.bp_modules.items():
            if info["kind"] == "cc_library_shared":
                self.assertEqual(
                    info["vintf_fragments"],
                    [],
                    f"{mod_name}: shared libhardware/RIL plugin must not attach vintf_fragments",
                )


if __name__ == "__main__":
    unittest.main()
