#!/usr/bin/env python3
"""审计 LRAE world 中的本地 model:// 资产与名称冲突。"""

import argparse
import collections
import csv
import os
import pathlib
import xml.etree.ElementTree as ET


def resolve_uri(uri, roots):
    if uri.startswith('model://'):
        relative = uri[len('model://'):].rstrip('/')
    elif uri.startswith('file://'):
        # Gazebo 的 file://media/... 相对于其 share/resource 路径解析。
        relative = uri[len('file://'):].rstrip('/')
    else:
        return None, 'non-model-uri'
    for label, root in roots:
        candidate = root / relative
        if candidate.exists():
            return candidate.resolve(), label
    return None, 'missing'


def audit(scene, repo_root, roots):
    world_path = repo_root / 'simworld' / 'worlds' / (
        'map_scene_{}.world'.format(scene))
    xml_root = ET.parse(world_path).getroot()
    world = xml_root.find('world')
    models = world.findall('model')
    includes = world.findall('include')
    instances = []
    for model in models:
        instances.append((model.get('name', ''), 'inline-model', ''))
    for include in includes:
        instances.append((include.findtext('name', ''), 'include',
                          include.findtext('uri', '')))
    instance_counts = collections.Counter(item[0] for item in instances)

    conflicts = []
    for model in models:
        for link in model.findall('link'):
            named_children = [(child.tag, child.get('name')) for child in link
                              if child.get('name')]
            counts = collections.Counter(name for _, name in named_children)
            for name, count in counts.items():
                if count > 1:
                    conflicts.append({
                        'model': model.get('name', ''),
                        'link': link.get('name', ''), 'name': name,
                        'types': '+'.join(tag for tag, child_name
                                        in named_children if child_name == name),
                    })

    uri_occurrences = collections.defaultdict(list)
    for model in models:
        for element in model.iter('uri'):
            if element.text:
                uri_occurrences[element.text.strip()].append(
                    model.get('name', ''))
    for include in includes:
        uri = (include.findtext('uri') or '').strip()
        if uri:
            uri_occurrences[uri].append(include.findtext('name') or '')
    assets = []
    for uri in sorted(uri_occurrences):
        resolved, source = resolve_uri(uri, roots)
        assets.append({
            'scene': scene, 'asset_uri': uri,
            'resolved_local_path': str(resolved) if resolved else '',
            'exists': bool(resolved), 'source': source,
            'size': (resolved.stat().st_size
                     if resolved and resolved.is_file() else ''),
            'instance_name': '|'.join(sorted(set(uri_occurrences[uri]))),
            'duplicate_instance': any(
                instance_counts[name] > 1 for name in uri_occurrences[uri]),
            'notes': ('directory' if resolved and resolved.is_dir() else ''),
        })
    plugins = [{
        'name': plugin.get('name', ''),
        'filename': plugin.get('filename', ''),
    } for plugin in xml_root.iter('plugin')]
    return {
        'scene': scene, 'world_path': str(world_path.resolve()),
        'world_size': world_path.stat().st_size,
        'models': len(models), 'includes': len(includes),
        'instances': instances, 'instance_counts': instance_counts,
        'name_conflicts': conflicts, 'assets': assets, 'plugins': plugins,
    }


def render_inventory(result, roots):
    lines = [
        'scene: {}'.format(result['scene']),
        'world: {}'.format(result['world_path']),
        'world_size_bytes: {}'.format(result['world_size']),
        'inline_models: {}'.format(result['models']),
        'includes: {}'.format(result['includes']),
        'model_roots:',
    ]
    lines.extend('  - {}: {}'.format(label, root) for label, root in roots)
    lines.append('')
    lines.append('instances:')
    for name, kind, uri in result['instances']:
        lines.append('  name={} type={} uri={} duplicate={}'.format(
            name, kind, uri or '-', result['instance_counts'][name] > 1))
    lines.extend(('', 'assets:'))
    for row in result['assets']:
        lines.append(
            '  uri={} | resolved={} | exists={} | source={} | size={} | '
            'instances={} | duplicate_instance={}'.format(
                row['asset_uri'], row['resolved_local_path'] or '-',
                row['exists'], row['source'], row['size'] or '-',
                row['instance_name'] or '-', row['duplicate_instance']))
    lines.extend(('', 'link_child_name_conflicts:'))
    if result['name_conflicts']:
        for item in result['name_conflicts']:
            lines.append('  model={} link={} name={} types={}'.format(
                item['model'], item['link'], item['name'], item['types']))
    else:
        lines.append('  none')
    lines.extend(('', 'plugins:'))
    if result['plugins']:
        lines.extend('  name={} filename={}'.format(
            item['name'], item['filename']) for item in result['plugins'])
    else:
        lines.append('  none')
    lines.append('')
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenes', type=int, nargs='+', default=[1, 2, 3, 4])
    parser.add_argument('--output-dir', required=True)
    args = parser.parse_args()
    script = pathlib.Path(__file__).resolve()
    repo_root = script.parents[2]
    workspace = repo_root.parent
    roots = [
        ('simworld', repo_root / 'simworld' / 'models'),
        ('supplementary', workspace / 'lrae_ws' / 'supplementary_models'),
        ('osrf', workspace / 'lrae_ws' / 'osrf_models'),
        ('gazebo-share', pathlib.Path('/usr/share/gazebo-11')),
    ]
    output = pathlib.Path(args.output_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    all_assets = []
    for scene in args.scenes:
        result = audit(scene, repo_root, roots)
        all_assets.extend(result['assets'])
        (output / 'scene{}_asset_inventory.txt'.format(scene)).write_text(
            render_inventory(result, roots))
    fields = [
        'scene', 'asset_uri', 'resolved_local_path', 'exists', 'source',
        'size', 'instance_name', 'duplicate_instance', 'notes',
    ]
    with open(output / 'scene_assets_manifest.csv', 'w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(all_assets)
    missing = [row for row in all_assets if not row['exists']]
    print('scenes={} assets={} missing={} output={}'.format(
        args.scenes, len(all_assets), len(missing), output))
    for row in missing:
        print('MISSING scene={} {}'.format(row['scene'], row['asset_uri']))


if __name__ == '__main__':
    main()
