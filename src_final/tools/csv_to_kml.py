#!/usr/bin/env python3
"""
csv_to_kml.py
Converts GPS coordinates from a CSV (produced by bag_to_csv.py) to a
KML file that can be opened directly in Google Earth.

Only rows with GPS status >= 0 (valid fix) are used.

Usage:
    python3 csv_to_kml.py run.csv
    python3 csv_to_kml.py run.csv --out trajectory.kml

Requires:
    pip3 install pandas
"""

import argparse
from pathlib import Path

import pandas as pd


KML_TEMPLATE = """<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2">
  <Document>
    <name>{name}</name>
    <description>Voiture RC GPS trajectory</description>

    <Style id="trackLine">
      <LineStyle>
        <color>ff0000ff</color>
        <width>3</width>
      </LineStyle>
    </Style>

    <Style id="startIcon">
      <IconStyle><color>ff00ff00</color><scale>1.2</scale></IconStyle>
    </Style>
    <Style id="endIcon">
      <IconStyle><color>ff0000ff</color><scale>1.2</scale></IconStyle>
    </Style>

    <Placemark>
      <name>START</name>
      <styleUrl>#startIcon</styleUrl>
      <Point><coordinates>{start_lon},{start_lat},0</coordinates></Point>
    </Placemark>

    <Placemark>
      <name>END</name>
      <styleUrl>#endIcon</styleUrl>
      <Point><coordinates>{end_lon},{end_lat},0</coordinates></Point>
    </Placemark>

    <Placemark>
      <name>Trajectory</name>
      <styleUrl>#trackLine</styleUrl>
      <LineString>
        <altitudeMode>clampToGround</altitudeMode>
        <coordinates>
{coordinates}
        </coordinates>
      </LineString>
    </Placemark>

  </Document>
</kml>
"""


def main():
    parser = argparse.ArgumentParser(description='Convert GPS CSV to KML for Google Earth.')
    parser.add_argument('csv_path', help='Path to the CSV file')
    parser.add_argument('--out', help='Output KML filename', default=None)
    args = parser.parse_args()

    csv_path = Path(args.csv_path)
    df = pd.read_csv(csv_path)

    required = {'gps_latitude', 'gps_longitude', 'gps_status'}
    if not required.issubset(df.columns):
        print('ERROR: CSV does not contain GPS columns (gps_latitude, gps_longitude, gps_status).')
        print('Make sure the bag was recorded with the /fix topic and GPS had a fix.')
        return

    # Keep only rows with a valid fix
    valid = df[df['gps_status'] >= 0].dropna(subset=['gps_latitude', 'gps_longitude'])

    if valid.empty:
        print('ERROR: No GPS rows with status >= 0 found. Was the car outdoors with a fix?')
        return

    print(f'Using {len(valid)} GPS points out of {len(df)} total rows.')

    # Build coordinate string: lon,lat,altitude (KML format)
    if 'gps_altitude' in df.columns:
        coord_lines = [
            f'          {row.gps_longitude},{row.gps_latitude},{row.gps_altitude:.1f}'
            for row in valid.itertuples()
        ]
    else:
        coord_lines = [
            f'          {row.gps_longitude},{row.gps_latitude},0'
            for row in valid.itertuples()
        ]

    first = valid.iloc[0]
    last  = valid.iloc[-1]

    kml = KML_TEMPLATE.format(
        name=csv_path.stem,
        start_lat=first.gps_latitude,
        start_lon=first.gps_longitude,
        end_lat=last.gps_latitude,
        end_lon=last.gps_longitude,
        coordinates='\n'.join(coord_lines),
    )

    out_path = Path(args.out) if args.out else csv_path.with_suffix('.kml')
    out_path.write_text(kml, encoding='utf-8')
    print(f'KML saved → {out_path}')
    print('Open this file in Google Earth to see the trajectory.')


if __name__ == '__main__':
    main()
