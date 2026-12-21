"""A car screen for navigation: the map fills it, with no camera picture or driving path.

One switch (navScreen) in the StarPort layout. While it is on this arrangement replaces the saved widget places, which come back
when it is turned off. Alerts, the engagement border, driver monitoring and the exit control stay.
"""
from openpilot.starpilot.system.starport.projection_layout import NAV_CARD, NAV_CARD_SIZE, NAV_MAP, cruise_size, layout_metadata_for_viewport

BACKGROUND = (12, 16, 25, 255)
MAP_SCALE = .5         # car screens have far fewer pixels than the canvas; at full size the map would outgrow its texture limit
CARD_WIDTH = 920
SPEED_FROM_RIGHT = 865
FAVORITES_Y = 480
AS_SAVED = ('driver_monitor', 'now_playing', 'pip_left', 'pip_right', 'stopped_timer', 'car_exit')


def enabled(document) -> bool:
  return document is not None and document.get('navScreen') is True


def speed_x(width) -> int:
  """Left edge of the speed; the MODEL strip is as wide and sits below it."""
  return width - SPEED_FROM_RIGHT


def draw_panel(rl, width) -> None:
  """A backing for the speed, the MODEL strip and the limit, matching the turn card beside it."""
  left, height = speed_x(width) - 20, card_height()
  rect = rl.Rectangle(left, 40, width - 40 - left, height)
  rl.draw_rectangle_rounded(rect, .2, 8, rl.Color(15, 13, 23, 235))
  rl.draw_rectangle_rounded_lines_ex(rect, .2, 8, 3, rl.Color(160, 126, 220, 190))


def end_area() -> dict:
  """The map's end-navigation button sits in the top left of this area: just below the turn card, which would cover it."""
  return {'x': 40, 'y': 40 + card_height(), 'width': 200, 'height': 200}


def card_height() -> int:
  return round(CARD_WIDTH * NAV_CARD_SIZE[1] / NAV_CARD_SIZE[0])


def arrange(document):
  """The layout to draw: the saved one, or the navigation screen when it is switched on."""
  if not enabled(document):
    return document
  width, height = document['canvas']['width'], document['canvas']['height']
  metadata = layout_metadata_for_viewport((width, height))['widgets']
  widgets = {key: dict(placed) if key in AS_SAVED else {**placed, 'enabled': False} for key, placed in document['widgets'].items()}
  shown = {
    NAV_MAP: {'x': 30, 'y': 30, 'width': width - 60, 'height': height - 60, 'opacity': 100},
    NAV_CARD: {'x': 40, 'y': 40, 'width': CARD_WIDTH, 'height': card_height()},
    'current_speed': {'x': speed_x(width), 'y': 30},
    'cruise_limits': {'x': width - 30 - cruise_size(metadata['cruise_limits']['default'])[0], 'y': 75},
  }
  for key, placed in shown.items():
    widgets[key] = {**metadata[key]['default'], **placed, 'enabled': True}
  for key in ('nav_home', 'nav_work'):
    if key in widgets:
      widgets[key] = {**document['widgets'][key], 'x': metadata[key]['default']['x'], 'y': FAVORITES_Y}
  return {**{key: value for key, value in document.items() if key != 'widgetOrder'}, 'widgets': widgets}
