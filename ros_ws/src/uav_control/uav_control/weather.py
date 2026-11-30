"""
Weather summary for the screens (Ben 24 Nov): wind speed and direction plus relative
conditions, from the call set's "environment" (call_sets.environment).

    weather.summary(env) -> {"wind_ms", "wind_from_deg", "wind_from", "wind_word",
                             "rain", "time_of_day", "light", "text"}
"""
COMPASS = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
# Beaufort scale wording (WMO), upper bound of each band in m/s
BEAUFORT = [(0.5, "calm"), (1.5, "light air"), (3.3, "light breeze"), (5.5, "gentle breeze"),
            (7.9, "moderate breeze"), (10.7, "fresh breeze"), (13.8, "strong breeze"),
            (17.1, "near gale"), (999.0, "gale")]


def summary(env):
    if not env:
        return {"text": "Night · moderate rain · calm", "wind_ms": 0.0, "wind_from_deg": None,
                "wind_from": None, "wind_word": "calm", "rain": "moderate", "time_of_day": "night", "light": "dark"}
    ms = float(env.get("wind_ms") or 0.0)
    deg = float(env.get("wind_from_deg") or 0.0) % 360
    word = next(w for top, w in BEAUFORT if ms < top)
    frm = COMPASS[int(round(deg / 45.0)) % 8]
    rain = str(env.get("rain") or "none")
    tod = str(env.get("time_of_day") or "night")
    b = float(env.get("brightness", 100) or 0)
    light = "dark" if tod == "night" or b < 35 else ("dim" if b < 70 else "bright")
    wind_txt = "Wind calm" if ms < 0.5 else f"Wind {ms:.0f} m/s from {frm} ({word})"
    rain_txt = "no rain" if rain == "none" else f"{rain} rain"
    text = f"{wind_txt} · {rain_txt} · {tod}, {light}"
    return {"wind_ms": ms, "wind_from_deg": deg, "wind_from": frm, "wind_word": word, "rain": rain,
            "time_of_day": tod, "light": light, "text": text}
