#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Writes a copy of a format-139 save that the format-143 game loads.

The game loads a save only at its own format. Between 139 and 143 three things changed: a shop's
sales got columns for what businesses buy, a household names the store that supplies it in place of
a search cursor, and medium and high industry went (parcel land use ids 8 and 9). A converted city
starts with no business sales and no supplying stores, which the first hours fill in.

    python3 tools/convert_save_139_to_143.py OLD.sqlite NEW.sqlite

The old file is only read. A save with medium or high industrial land is refused.
"""

import shutil
import sqlite3
import sys
from pathlib import Path


def convert(old: Path, new: Path) -> None:
    if new.exists():
        raise SystemExit(f"{new} exists already")
    with sqlite3.connect(f"file:{old}?mode=ro", uri=True) as source:
        version = source.execute("SELECT version FROM save_meta").fetchone()[0]
        if version != 139:
            raise SystemExit(f"{old} is format {version}, not 139")
        for table, column in (
            ("parcel_lines", "value"),
            ("parcel_built", "land_use"),
            ("parcel_supply_owners", "land_use"),
        ):
            rows = source.execute(f"SELECT COUNT(*) FROM {table} WHERE {column} IN (8, 9)")
            if rows.fetchone()[0]:
                raise SystemExit(f"{old} has medium or high industrial land ({table})")
    shutil.copyfile(old, new)
    city = sqlite3.connect(new)
    with city:
        for column in ("business_need", "hour_business_need", "hour_business_collected"):
            city.execute(
                f"ALTER TABLE service_sales_resources ADD COLUMN {column} REAL NOT NULL DEFAULT 0"
            )
        city.execute("ALTER TABLE households DROP COLUMN replenishment_search_cursor")
        city.execute("ALTER TABLE households ADD COLUMN supply_store INTEGER NOT NULL DEFAULT -1")
        city.execute("UPDATE save_meta SET version = 143")
    city.close()


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    convert(Path(sys.argv[1]), Path(sys.argv[2]))
