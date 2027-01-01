"""Look of the GUI: page header and CSS. Colours come from the theme in launch.py."""

# The centre-of-mass symbol used on engineering drawings
COM_MARK = (
    '<svg width="44" height="44" viewBox="0 0 44 44" aria-hidden="true">'
    '<circle cx="22" cy="22" r="20" fill="none" stroke="#E6ECEF" stroke-width="2"/>'
    '<path d="M22 22V2A20 20 0 0 1 42 22ZM22 22V42A20 20 0 0 1 2 22Z" fill="#E6ECEF"/></svg>'
)

HEADER = (
    f'<div class="app-head">{COM_MARK}<div><h1>Mass &amp; Inertia Manager</h1>'
    "<p>Inspect, correct and export the physical properties of your robot.</p></div></div>"
)

CSS = """
<style>
.block-container { max-width: 1280px; padding-top: 3.5rem; }
.app-head { display: flex; gap: 1rem; align-items: center; margin-bottom: 1.25rem; }
.app-head svg { flex: none; }
.app-head h1 { font-size: 1.9rem; font-weight: 600; margin: 0; padding: 0; }
.app-head p { margin: 0; color: #9AAAB4; }
[data-testid="stSidebar"] { border-right: 1px solid #2A3842; }
[data-testid="stMetric"] {
  background: #182229; border: 1px solid #2A3842; border-radius: 10px; padding: .8rem 1rem;
}
[data-testid="stMetricValue"] { font-size: 1.6rem; font-variant-numeric: tabular-nums; }
[data-testid="stMetricLabel"] { color: #9AAAB4; }
.stTabs [data-baseweb="tab-list"] { gap: 1.5rem; }
</style>
"""
