"""Generate the Grafana dashboard JSON for the home Socomec energy meter (IoT schema v1 + legacy)."""
import json
import sys

DS = {"type": "influxdb", "uid": "af9zcb7z958n4c"}  # influxdb [tng_home]
BUCKET = "tng_home"
TZ = 'import "date"\nimport "timezone"\n\noption location = timezone.location(name: "Africa/Casablanca")\n\n'

# data_kind (schema v1) -> legacy field in measurement nrj_points_soco, legacy scale to v1 unit
LEGACY = {
    "voltage": ("soco_volt", 1),
    "current": ("soco_amps", 1),
    "frequency": ("soco_freq", 1),
    "power": ("soco_activ_pow", 1),
    "reactive_power": ("soco_react_pow", 1),
    "apparent_power": ("soco_appart_pow", 1),
    "power_factor": ("soco_sum_pow_fact", 1),
    "energy": ("soco_tot_pos_act_energy", 0.001),          # Wh -> kWh
    "reactive_energy": ("soco_tot_pos_react_energy", 0.001),
    "energy_export": ("soco_tot_neg_act_energy", 0.001),
    "reactive_energy_export": ("soco_tot_neg_react_energy", 0.001),
}


def pred(kind):
    """Flux predicate matching one quantity in both the v1 schema and the legacy measurement."""
    lf, _ = LEGACY[kind]
    return (f'(r._measurement == "telemetry" and r.asset_id == "socomec_main" and r.data_kind == "{kind}" '
            f'and r._field == "value") or (r._measurement == "nrj_points_soco" and r._field == "{lf}")')


def unify(kind, name):
    """Map both sources onto one float series named `name`, legacy values rescaled to v1 units."""
    _, scale = LEGACY[kind]
    val = (f'if r._measurement == "nrj_points_soco" then float(v: r._value) * {scale} else float(v: r._value)'
           if scale != 1 else 'float(v: r._value)')
    return f'  |> map(fn: (r) => ({{_start: r._start, _stop: r._stop, _time: r._time, _value: {val}, _field: "{name}"}}))\n'


def series(kinds_names, fn="mean"):
    """Time series query for one or more quantities, aggregated per Grafana interval."""
    parts = []
    for i, (kind, name) in enumerate(kinds_names):
        parts.append(
            f't{i} = from(bucket: "{BUCKET}")\n'
            f'  |> range(start: v.timeRangeStart, stop: v.timeRangeStop)\n'
            f'  |> filter(fn: (r) => {pred(kind)})\n'
            f'  |> aggregateWindow(every: v.windowPeriod, fn: {fn}, createEmpty: false)\n'
            + unify(kind, name))
    tables = ", ".join(f"t{i}" for i in range(len(kinds_names)))
    src = f'union(tables: [{tables}])' if len(kinds_names) > 1 else "t0"  # union() needs >= 2 streams
    return ("\n".join(parts) + f'\n{src}\n'
            '  |> group(columns: ["_field"])\n  |> sort(columns: ["_time"])\n'
            '  |> keep(columns: ["_time", "_value", "_field"])\n')


def last_value(kind, name):
    return (f'from(bucket: "{BUCKET}")\n  |> range(start: -1h)\n'
            f'  |> filter(fn: (r) => {pred(kind)})\n  |> last()\n' + unify(kind, name)
            + '  |> group()\n  |> sort(columns: ["_time"])\n  |> last()\n')


def consumption_buckets(every, start_expr, name="Consommation"):
    """Energy consumed per calendar bucket (local time), from the cumulative index."""
    return (TZ +
            f'from(bucket: "{BUCKET}")\n'
            f'  |> range(start: date.sub(d: {every}, from: {start_expr}), stop: v.timeRangeStop)\n'
            f'  |> filter(fn: (r) => {pred("energy")})\n'
            f'  |> aggregateWindow(every: {every}, fn: max, createEmpty: false, timeSrc: "_start")\n'
            + unify("energy", name)
            + f'  |> group(columns: ["_field"])\n'
            f'  |> aggregateWindow(every: {every}, fn: max, createEmpty: false, timeSrc: "_start")\n'
            '  |> difference(nonNegative: true)\n'
            '  |> filter(fn: (r) => r._time >= v.timeRangeStart)\n'
            '  |> keep(columns: ["_time", "_value", "_field"])\n')


def since(start_expr, name):
    """Energy consumed between `start_expr` and now: last index - first index (legacy included)."""
    first = []
    for src, filt in (("o", 'r._measurement == "nrj_points_soco" and r._field == "soco_tot_pos_act_energy"'),
                      ("n", 'r._measurement == "telemetry" and r.asset_id == "socomec_main" '
                            'and r.data_kind == "energy" and r._field == "value"')):
        for fn in ("first", "last"):
            first.append(
                f'{src}{fn} = from(bucket: "{BUCKET}")\n  |> range(start: start)\n'
                f'  |> filter(fn: (r) => {filt})\n'
                f'  |> aggregateWindow(every: 1h, fn: {"first" if fn == "first" else "max"}, createEmpty: false)\n'
                '  |> filter(fn: (r) => float(v: r._value) > 0.0)\n'
                f'  |> {fn}()\n' + unify("energy", fn))
    return (TZ + f'start = {start_expr}\n\n' + "\n".join(first) + '\n'
            'b = union(tables: [ofirst, nfirst]) |> group() |> sort(columns: ["_time"]) |> first()\n'
            'e = union(tables: [olast, nlast]) |> group() |> sort(columns: ["_time"]) |> last()\n\n'
            'union(tables: [b, e])\n  |> sort(columns: ["_time"])\n  |> difference()\n'
            f'  |> map(fn: (r) => ({{_time: r._time, _value: r._value, _field: "{name}"}}))\n')


BILLING_START = '''if date.monthDay(t: now()) >= int(v: "${PivotDay}") then
    date.add(d: duration(v: string(v: int(v: "${PivotDay}") - 1) + "d"), to: date.truncate(t: now(), unit: 1mo))
  else
    date.add(d: duration(v: string(v: int(v: "${PivotDay}") - 1) + "d"), to: date.add(d: -1mo, to: date.truncate(t: now(), unit: 1mo)))'''

NODE = '(r._measurement == "status" and r.asset_id == "esp32_socomec" and r.data_kind == "{k}" and r._field == "value")'


def node_series(k, name):
    return (f'from(bucket: "{BUCKET}")\n  |> range(start: v.timeRangeStart, stop: v.timeRangeStop)\n'
            f'  |> filter(fn: (r) => {NODE.format(k=k)})\n'
            f'  |> aggregateWindow(every: v.windowPeriod, fn: mean, createEmpty: false)\n'
            f'  |> map(fn: (r) => ({{_time: r._time, _value: float(v: r._value), _field: "{name}"}}))\n')


# ---------------------------------------------------------------- panels
pid = 0
panels = []


def panel(ptype, title, query, x, y, w, h, unit=None, desc="", **extra):
    global pid
    pid += 1
    p = {
        "id": pid, "type": ptype, "title": title, "description": desc, "datasource": DS,
        "gridPos": {"x": x, "y": y, "w": w, "h": h},
        "targets": [{"refId": "A", "datasource": DS, "query": query}],
        "fieldConfig": {"defaults": {"unit": unit} if unit else {}, "overrides": []},
        "options": {},
    }
    for k, v in extra.items():
        if k == "defaults":
            p["fieldConfig"]["defaults"].update(v)
        elif k == "overrides":
            p["fieldConfig"]["overrides"] = v
        else:
            p[k] = v
    panels.append(p)
    return p


def thresholds(*steps):
    return {"mode": "absolute", "steps": [{"color": c, "value": v} for c, v in steps]}


def stat(title, query, x, y, w, unit, decimals, th, desc="", spark=False, **extra):
    return panel("stat", title, query, x, y, w, 4, unit, desc,
                 defaults={"decimals": decimals, "thresholds": th, "color": {"mode": "thresholds"},
                           "noValue": "—"},
                 options={"reduceOptions": {"calcs": ["lastNotNull"], "fields": "", "values": False},
                          "colorMode": "value", "graphMode": "area" if spark else "none",
                          "justifyMode": "center", "textMode": "value", "wideLayout": True,
                          "showPercentChange": False},
                 **extra)


def ts(title, query, x, y, w, h, unit, desc="", fill=15, decimals=None, overrides=None, legend_calcs=None,
       draw="line", **extra):
    custom = {"drawStyle": draw, "lineWidth": 1, "fillOpacity": fill, "gradientMode": "opacity",
              "showPoints": "never", "spanNulls": 300000, "lineInterpolation": "linear",
              "axisSoftMin": 0 if unit in ("watt", "amp", "kwatth") else None}
    if draw == "bars":
        custom.update({"fillOpacity": 80, "gradientMode": "none", "barAlignment": -1})
    custom = {k: v for k, v in custom.items() if v is not None}
    d = {"custom": custom, "color": {"mode": "palette-classic"}}
    d.update(extra.pop("defaults", {}))
    if decimals is not None:
        d["decimals"] = decimals
    return panel("timeseries", title, query, x, y, w, h, unit, desc, defaults=d,
                 overrides=overrides or [],
                 options={"legend": {"displayMode": "table", "placement": "bottom",
                                     "calcs": legend_calcs or ["mean", "max", "min"]},
                          "tooltip": {"mode": "multi", "sort": "none"}}, **extra)


def row(title, y, collapsed=False, children=None):
    global pid
    pid += 1
    r = {"id": pid, "type": "row", "title": title, "collapsed": collapsed,
         "gridPos": {"x": 0, "y": y, "w": 24, "h": 1}, "panels": children or []}
    panels.append(r)
    return r


# Row 0 : synthèse
y = 0
stat("Puissance instantanée", last_value("power", "Puissance"), 0, y, 4, "watt", 0,
     thresholds(("green", None), ("orange", 2500), ("red", 5000)), spark=False)
stat("Consommation aujourd'hui", since('date.truncate(t: now(), unit: 1d)', "Aujourd'hui"), 4, y, 4, "kwatth", 2,
     thresholds(("blue", None)), desc="Depuis minuit (heure du Maroc).")
stat("Consommation depuis la relève", since(BILLING_START, "Période"), 8, y, 5, "kwatth", 1,
     thresholds(("purple", None)),
     desc="Depuis le jour de relève choisi en haut (variable « Jour de relève »). Raccorde l'ancien format nrj_points_soco.")
stat("Index compteur", last_value("energy", "Index"), 13, y, 4, "kwatth", 1, thresholds(("text", None)),
     desc="Index cumulé d'énergie active consommée (Ea+).")
stat("Tension", last_value("voltage", "Tension"), 17, y, 3, "volt", 1,
     thresholds(("red", None), ("orange", 207), ("green", 212), ("orange", 248), ("red", 253)),
     desc="Plage normale 230 V ±10 %.")
stat("Dernière mesure", 'from(bucket: "tng_home")\n  |> range(start: -24h)\n'
     f'  |> filter(fn: (r) => {pred("power")})\n  |> last()\n  |> map(fn: (r) => ({{_time: r._time, _value: 0.0}}))\n  |> group()\n  |> sort(columns: ["_time"])\n  |> last()\n'
     '  |> map(fn: (r) => ({_time: r._time, _field: "age", _value: float(v: uint(v: now()) - uint(v: r._time)) / 1000000000.0}))\n',
     20, y, 4, "s", 0, thresholds(("green", None), ("orange", 30), ("red", 120)),
     desc="Âge du dernier point reçu. Rouge au-delà de 2 min : boîtier hors ligne ou ingest en panne.",
     )

# Row 1 : puissance
y = 4
ts("Puissance active", series([("power", "Puissance active")]), 0, y, 24, 9, "watt", fill=20, decimals=0,
   desc="Moyenne par intervalle d'affichage.")

# Row 2 : consommation
y = 13
ts("Consommation par heure", consumption_buckets("1h", "v.timeRangeStart"), 0, y, 12, 9, "kwatth",
   draw="bars", decimals=2, legend_calcs=["sum", "mean", "max"],
   desc="Énergie consommée par heure sur la période affichée (différence d'index).")
ts("Consommation par jour (30 j)", consumption_buckets("1d", "v.timeRangeStart"), 12, y, 12, 9, "kwatth",
   draw="bars", decimals=1, legend_calcs=["sum", "mean", "max"], timeFrom="30d", hideTimeOverride=False,
   desc="Énergie consommée par jour calendaire (heure du Maroc), 30 derniers jours.")

# Row 3 : réseau
y = 22
ts("Courant", series([("current", "Courant")]), 0, y, 12, 8, "amp", decimals=2)
ts("Tension et fréquence", series([("voltage", "Tension"), ("frequency", "Fréquence")]), 12, y, 12, 8, "volt",
   decimals=1, overrides=[{"matcher": {"id": "byName", "options": "Fréquence"},
                           "properties": [{"id": "unit", "value": "hertz"}, {"id": "decimals", "value": 2},
                                          {"id": "custom.axisPlacement", "value": "right"}]}])

# Row 4 : qualité
y = 30
ts("Puissances apparente et réactive", series([("apparent_power", "Apparente"), ("reactive_power", "Réactive")]),
   0, y, 12, 8, "voltamp", decimals=0,
   overrides=[{"matcher": {"id": "byName", "options": "Réactive"},
               "properties": [{"id": "unit", "value": "voltampreact"}]}])
ts("Facteur de puissance", series([("power_factor", "Facteur de puissance")]), 12, y, 12, 8, "none",
   decimals=2, fill=0, defaults={"min": -1, "max": 1},
   desc="Signe donné par le compteur : négatif = capacitif (leading), positif = inductif (lagging).")

# Row 5 : boîtier (repliée)
y = 38
children = []
for i, (k, name, unit, dec) in enumerate([("rssi", "RSSI Wi-Fi", "dBm", 0), ("free_heap", "Mémoire libre", "bytes", 0),
                                         ("uptime", "Uptime", "s", 0)]):
    before = len(panels)
    ts(name, node_series(k, name), i * 8, y + 1, 8, 7, unit, decimals=dec, fill=10, legend_calcs=["last", "min"])
    children.append(panels.pop(before))
row("Boîtier esp32_socomec", y, collapsed=True, children=children)

dashboard = {
    "title": "Maison — Consommation électrique",
    "uid": "home-energy-socomec",
    "description": "Compteur Socomec Countis E13 via ESP32 (schéma IoT v1, bucket tng_home), raccordé à l'historique nrj_points_soco.",
    "tags": ["energy", "socomec", "tng_home"],
    "timezone": "browser",
    "editable": True,
    "graphTooltip": 1,
    "refresh": "1m",
    "time": {"from": "now-24h", "to": "now"},
    "schemaVersion": 41,
    "templating": {"list": [{
        "name": "PivotDay", "label": "Jour de relève", "type": "custom",
        "query": ",".join(str(i) for i in range(1, 29)),
        "current": {"text": "17", "value": "17"}, "hide": 0, "multi": False, "includeAll": False,
        "options": [{"text": str(i), "value": str(i), "selected": i == 17} for i in range(1, 29)],
    }]},
    "annotations": {"list": []},
    "links": [],
    "panels": panels,
}

json.dump(dashboard, open(sys.argv[1], "w", encoding="utf-8"), ensure_ascii=False, indent=2)
print(f"{len(panels)} top-level panels written to {sys.argv[1]}")
