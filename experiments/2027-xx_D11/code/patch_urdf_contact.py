#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24 instrumentation: add contact sensors to the UGV links (collision metric).

Ignition Fortress exposes contact *sensors* (one per link, referencing that
link's collision names); there is no world-wide /world/<w>/contacts topic. The
sensors publish ignition.msgs.Contacts to /contact/<link>, recorded by the run
harness with `ign topic -e`. Applied uniformly to all methods (robot model is
shared), so the collision criterion stays method-independent.

Usage: patch_urdf_contact.py <ugv.urdf.xacro> [--revert]
"""
import re
import sys

MARKER = '<!-- T24 contact sensors -->'


def sensor_block(link, collisions):
    names = ''.join('        <collision>%s</collision>\n' % c for c in collisions)
    return (
        '    %s\n'
        '    <sensor name="contact_%s" type="contact">\n'
        '      <always_on>1</always_on>\n'
        '      <update_rate>50</update_rate>\n'
        '      <topic>/contact/%s</topic>\n'
        '      <contact>\n'
        '%s'
        '      </contact>\n'
        '    </sensor>\n' % (MARKER, link, link, names))


LINKS = {
    'base_link': ['body_collision'],
    'left_track': ['left_band_collision'],
    'right_track': ['right_band_collision'],
}


def main():
    path = sys.argv[1]
    revert = '--revert' in sys.argv
    text = open(path, encoding='utf-8').read()
    if revert:
        text = re.sub(r'    %s\n.*?</sensor>\n' % re.escape(MARKER), '', text, flags=re.S)
        open(path, 'w', encoding='utf-8').write(text)
        print('reverted', path)
        return 0
    if MARKER in text:
        print('already patched')
        return 0
    for link, collisions in LINKS.items():
        start = text.find('<link name="%s">' % link)
        if start < 0:
            print('missing link', link)
            continue
        end = text.find('</link>', start)
        if end < 0:
            print('missing closing tag', link)
            continue
        text = text[:end] + sensor_block(link, collisions) + text[end:]
    open(path, 'w', encoding='utf-8').write(text)
    print('patched', path)
    return 0


if __name__ == '__main__':
    sys.exit(main())
