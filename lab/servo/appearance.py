"""Render-only indoor workbench profile. No geometry, sensors or physics changes.

BIKE_APPEARANCE=legacy reproduces the original optical fixture for A/B checks.
Surface images are generated locally by tools/make_surface_textures.py.
"""
import os
from pathlib import Path
from xml.etree.ElementTree import SubElement


def enhanced():
    value = os.environ.get('BIKE_APPEARANCE', 'workshop')
    if value not in ('legacy', 'workshop'):
        raise ValueError('BIKE_APPEARANCE must be legacy or workshop')
    return value == 'workshop'


def configure(root):
    if not enhanced():
        return
    visual = root.find('visual')
    visual.find('headlight').set('ambient', '.35 .35 .35')
    visual.find('headlight').set('diffuse', '.48 .48 .48')
    visual.find('headlight').set('specular', '.08 .08 .08')
    visual.find('quality').set('shadowsize', '4096')
    assets = root.find('asset')
    folder = Path(__file__).resolve().parents[1] / 'assets/surfaces'
    for name in ('oak', 'brushed', 'rubber', 'paint'):
        SubElement(assets, 'texture', name='surface_'+name, type='2d',
                   file=str(folder/(name+'.png')))
    profiles = {
        'oak': ('oak', '1 1 1 1', '.04', '.12', '2 1'),
        'fixture': ('paint', '.24 .30 .33 1', '.10', '.22', '3 3'),
        'tire': ('rubber', '.095 .10 .105 1', '.025', '.08', '6 2'),
        'rotorsteel': ('brushed', '.82 .83 .84 1', '.38', '.52', '2 2'),
        'ringmetal': ('brushed', '.21 .23 .24 1', '.22', '.40', '2 2'),
        'toolmetal': ('brushed', '.71 .73 .75 1', '.45', '.58', '2 2'),
        'rim': ('brushed', '.39 .41 .43 1', '.34', '.50', '2 2'),
    }
    for mat in assets.findall('material'):
        if mat.get('name') in profiles:
            texture, rgba, spec, shine, repeat = profiles[mat.get('name')]
            mat.attrib.update(texture='surface_'+texture, rgba=rgba,
                              specular=spec, shininess=shine, texrepeat=repeat,
                              texuniform='true')
    light = root.find('worldbody/light')
    light.attrib.update(pos='-.45 -.65 1.65', dir='.25 .30 -1',
                        diffuse='.62 .62 .60', specular='.28 .28 .28',
                        castshadow='true')
    # A weaker neutral fill keeps shadowed fiducials readable; not an emissive mark.
    SubElement(root.find('worldbody'), 'light', name='workshop_fill',
               pos='.8 -.1 1.3', dir='-.4 0 -1', diffuse='.15 .15 .16',
               specular='.06 .06 .06', castshadow='false')
