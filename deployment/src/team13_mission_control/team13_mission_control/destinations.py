"""Named-destination configuration: loading, schema checks and name lookup (no ROS needed)."""
from dataclasses import dataclass, field
import math
from pathlib import Path
import re

import yaml


class DestinationError(ValueError):
    """Invalid destination file or unknown destination name."""


def normalize(name):
    """Case-, space-, hyphen- and underscore-insensitive key: 'North_Room' -> 'north room'."""
    return re.sub(r'[\s_\-]+', ' ', str(name)).strip().lower()


@dataclass(frozen=True)
class Destination:
    name: str
    x: float
    y: float
    yaw: float
    aliases: tuple = ()
    description: str = ''
    provenance: str = ''

    def quaternion(self):
        """(x, y, z, w) for a planar heading."""
        return 0.0, 0.0, math.sin(self.yaw / 2), math.cos(self.yaw / 2)


@dataclass
class DestinationSet:
    frame_id: str
    home: str
    destinations: dict = field(default_factory=dict)  # canonical name -> Destination
    min_goal_clearance_m: float = 0.19
    map_image_sha256: str = ''
    source: str = ''
    _keys: dict = field(default_factory=dict, repr=False)  # normalized key -> canonical name

    def names(self):
        return list(self.destinations)

    def lookup(self, requested):
        """Return the Destination for a name or alias; raise DestinationError otherwise."""
        key = normalize(requested)
        if not key:
            raise DestinationError('Empty destination name')
        if key not in self._keys:
            raise DestinationError(
                f'Unknown destination "{requested}". Known destinations: '
                + ', '.join(self.destinations))
        return self.destinations[self._keys[key]]

    def home_destination(self):
        return self.destinations[self.home]


def _number(entry, key, where):
    value = entry.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise DestinationError(f'{where}: "{key}" must be a number, got {value!r}')
    value = float(value)
    if not math.isfinite(value):
        raise DestinationError(f'{where}: "{key}" must be finite')
    return value


def parse(data, source=''):
    """Validate the YAML structure and build a DestinationSet."""
    if not isinstance(data, dict):
        raise DestinationError(f'{source}: top level must be a mapping')
    if data.get('schema_version') != 1:
        raise DestinationError(f'{source}: unsupported schema_version {data.get("schema_version")!r}')
    frame = data.get('frame_id')
    if not isinstance(frame, str) or not frame:
        raise DestinationError(f'{source}: frame_id must be a non-empty string')
    entries = data.get('destinations')
    if not isinstance(entries, list) or not entries:
        raise DestinationError(f'{source}: destinations must be a non-empty list')
    result = DestinationSet(frame_id=frame, home=str(data.get('home', '')), source=str(source),
                            map_image_sha256=str(data.get('map_image_sha256', '')))
    clearance = data.get('min_goal_clearance_m', 0.19)
    result.min_goal_clearance_m = _number({'c': clearance}, 'c', f'{source}: min_goal_clearance_m')
    for index, entry in enumerate(entries):
        where = f'{source}: destinations[{index}]'
        if not isinstance(entry, dict):
            raise DestinationError(f'{where} must be a mapping')
        unknown = set(entry) - {'name', 'aliases', 'x', 'y', 'yaw', 'description', 'provenance'}
        if unknown:
            raise DestinationError(f'{where}: unknown keys {sorted(unknown)}')
        name = entry.get('name')
        if not isinstance(name, str) or not normalize(name):
            raise DestinationError(f'{where}: name must be a non-empty string')
        aliases = entry.get('aliases') or []
        if not isinstance(aliases, list) or not all(isinstance(a, str) for a in aliases):
            raise DestinationError(f'{where}: aliases must be a list of strings')
        yaw = _number(entry, 'yaw', where)
        if abs(yaw) > math.pi + 1e-6:
            raise DestinationError(f'{where}: yaw must be in [-pi, pi] radians')
        destination = Destination(name=name, x=_number(entry, 'x', where), y=_number(entry, 'y', where),
                                  yaw=yaw, aliases=tuple(aliases),
                                  description=str(entry.get('description', '')),
                                  provenance=str(entry.get('provenance', '')))
        if name in result.destinations:
            raise DestinationError(f'{where}: duplicate name "{name}"')
        for key in [name, *aliases]:
            k = normalize(key)
            if k in result._keys:
                raise DestinationError(f'{where}: "{key}" collides with "{result._keys[k]}"')
            result._keys[k] = name
        result.destinations[name] = destination
    if result.home not in result.destinations:
        raise DestinationError(f'{source}: home "{result.home}" is not a listed destination')
    return result


def default_path():
    """Installed share/config file, falling back to this source checkout."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory('team13_mission_control')) / 'config/destinations.yaml'
        if path.is_file():
            return path
    except Exception:  # Not installed (source checkout or no ROS environment).
        pass
    return Path(__file__).resolve().parents[1] / 'config/destinations.yaml'


def load(path=None):
    path = Path(path) if path else default_path()
    try:
        data = yaml.safe_load(path.read_text())
    except OSError as error:
        raise DestinationError(f'Cannot read destination file {path}: {error}') from error
    except yaml.YAMLError as error:
        raise DestinationError(f'Invalid YAML in {path}: {error}') from error
    return parse(data, source=str(path))
