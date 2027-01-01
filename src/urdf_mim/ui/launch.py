"""Launcher for the Streamlit GUI."""

from __future__ import annotations

import sys
from pathlib import Path


def main():
    try:
        from streamlit.web import cli as stcli
    except ImportError:
        print("Streamlit is required. Install with:  pip install streamlit")
        sys.exit(1)

    app_path = Path(__file__).resolve().parent / "streamlit_app.py"
    sys.argv = [
        "streamlit",
        "run",
        str(app_path),
        "--server.headless",
        "true",
        "--browser.gatherUsageStats",
        "false",
        "--theme.base", "dark",
        "--theme.primaryColor", "#238B96",
        "--theme.backgroundColor", "#10171C",
        "--theme.secondaryBackgroundColor", "#182229",
        "--theme.textColor", "#E6ECEF",
    ]
    stcli.main()


if __name__ == "__main__":
    main()
