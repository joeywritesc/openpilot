import copy
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.starpilot.system.starport import projection_layout as layout
from openpilot.starpilot.system.starport import projection_nav_screen as nav
from openpilot.starpilot.system.starport.projection_favorites import MAP_END, ProjectionFavorites
from openpilot.starpilot.system.starport.projection_onroad import ProjectionOnroad
from openpilot.starpilot.system.starport.projection_pedal_strip import SIZE as STRIP, TOP, ProjectionPedalStrip
from openpilot.starpilot.system.starport.projection_turn_buttons import SIZE as BUTTON, ProjectionTurnButtons
from openpilot.starpilot.ui.navigation_favorites_state import map_end_rect
from openpilot.starpilot.ui.onroad_customization import default_document

VIEWPORTS = ((1860, 1909), (1860, 1080), (1920, 1080), (2560, 1080))


def document(viewport=VIEWPORTS[0], on=True):
  return {**layout.default_layout_for_viewport(viewport), 'navScreen': on}


def boxes(doc):
  """Everything on the screen that must stay readable, by name."""
  width, height = viewport = doc['canvas']['width'], doc['canvas']['height']
  placed, metadata = doc['widgets'], layout.layout_metadata_for_viewport(viewport)['widgets']
  strip = ProjectionPedalStrip(None, None, viewport, None)
  strip.place(nav.speed_x(width))
  result = {'strip': (strip.x, TOP, *STRIP)}
  for side, at in ProjectionTurnButtons(None, None, viewport).rects.items():
    result[f'button {side}'] = (*at, *BUTTON)
  area = nav.end_area()
  x, y, size = map_end_rect(area['x'], area['y'], area['width'], area['height'])
  result['end'] = (x, y, size, size)
  for key in ('nav_card', 'current_speed', 'driver_monitor', 'car_exit'):
    result[key] = (placed[key]['x'], placed[key]['y'], *layout.placement_size(key, metadata[key], placed[key], doc))
  return result, width, height


def overlap(a, b):
  return a[0] < b[0] + b[2] and b[0] < a[0] + a[2] and a[1] < b[1] + b[3] and b[1] < a[1] + a[3]


def test_off_by_default_and_off_leaves_the_layout_alone():
  saved = layout.default_layout_for_viewport(VIEWPORTS[0])
  assert saved['navScreen'] is False and nav.arrange(saved) is saved
  assert nav.arrange(None) is None and not nav.enabled(None)
  assert not nav.enabled({'navScreen': 1})


@pytest.mark.parametrize('viewport', VIEWPORTS)
def test_arrangement_is_a_valid_layout_and_nothing_overlaps(viewport):
  doc = nav.arrange(document(viewport))
  assert layout.validate_layout_for_viewport(doc, viewport)['widgets'] == doc['widgets']
  placed, width, height = boxes(doc)
  for name, (x, y, w, h) in placed.items():
    assert x >= 30 and y >= 30 and x + w <= width - 30 and y + h <= height - 30, name
  names = list(placed)
  for i, a in enumerate(names):
    for b in names[i + 1:]:
      assert not overlap(placed[a], placed[b]), (a, b)


def test_shows_the_map_card_speed_and_limit_and_hides_driving_widgets():
  saved = document()
  saved['widgets']['nav_card']['enabled'] = saved['widgets']['current_speed']['enabled'] = False
  before = copy.deepcopy(saved)
  widgets = nav.arrange(saved)['widgets']
  assert saved == before
  assert {key for key, value in widgets.items() if value['enabled']} == {
    'nav_map', 'nav_card', 'current_speed', 'cruise_limits', 'driver_monitor', 'now_playing', 'pip_left', 'pip_right', 'car_exit'}
  assert (widgets['nav_map']['width'], widgets['nav_map']['height'], widgets['nav_map']['opacity']) == (1800, 1849, 100)


def test_keeps_saved_choices_and_draws_the_map_below_everything():
  saved = document()
  saved['widgets']['now_playing']['enabled'] = False
  saved['widgets']['nav_home']['enabled'] = True
  saved['widgetOrder'] = [key for key in layout.layout_metadata_for_viewport(VIEWPORTS[0])['widgetOrder'] if key != 'nav_map'] + ['nav_map']
  doc = nav.arrange(saved)
  assert not doc['widgets']['now_playing']['enabled']
  assert doc['widgets']['nav_home']['enabled'] and not doc['widgets']['nav_work']['enabled']
  assert doc['widgets']['nav_home']['y'] >= 40 + nav.card_height()
  assert layout.projection_customization(doc, default_document())['widgetOrder']['large'][0] == 'nav_map'


def test_switch_survives_saving_and_bad_values_are_refused():
  saved = document()
  assert layout.decode_layout_for_viewport(json.dumps(saved).encode(), VIEWPORTS[0])['navScreen'] is True
  with pytest.raises(ValueError):
    layout.validate_layout_for_viewport({**saved, 'navScreen': 1}, VIEWPORTS[0])
  del saved['navScreen']
  assert layout.validate_layout_for_viewport(saved, VIEWPORTS[0])['navScreen'] is False


def screen(on):
  view: ProjectionOnroad = object.__new__(ProjectionOnroad)
  view.width, view.height = VIEWPORTS[0]
  view.native = SimpleNamespace(rl=Mock(), ui_state=SimpleNamespace(started=True, sm=None))
  view.camera = Mock(stream_type='narrow')
  view.onroad, view.adapter, view.map, view.map_feed, view._map_lease = Mock(), Mock(), Mock(), Mock(), Mock()
  view.favorites = view.now_playing_feed = view.jetlink_feed = view.layout_watcher = view.camera_stream = None
  view.pedal_strip = ProjectionPedalStrip(None, None, VIEWPORTS[0], None)
  view.apply_layout({**document(on=on), 'widgets': {**document()['widgets'], 'nav_map': {**document()['widgets']['nav_map'], 'enabled': True}}})
  return view


def test_camera_is_replaced_but_still_paces_frames():
  state = SimpleNamespace(appearance=SimpleNamespace(camera_view=0), reverse_driver_camera=False, customization={'roadColors': {'large': {}}})
  view = screen(True)
  view._camera_layer('rect', state)
  view.camera.render_camera_model_layer.assert_not_called()
  view.native.rl.draw_rectangle_rec.assert_called_once()
  assert view.camera_stream == 'narrow'


@pytest.mark.parametrize('on', (True, False))
def test_map_size_panel_and_strip_follow_the_switch(on):
  view = screen(on)
  view.prepare()
  _, width, height = view.map.prepare.call_args.args
  assert (width, height) == ((900, 924.5) if on else (560, 420))
  assert view.map.fullscreen is on
  view._map_layer(None, None)
  assert view.native.rl.draw_rectangle_rounded.called is on
  assert view.pedal_strip.x == (995 if on else 640)


def test_strip_returns_to_the_centre_when_switched_off():
  view = screen(True)
  view.apply_layout(document(on=False))
  assert view.pedal_strip.x == 640
  assert view.customization['widgets'] == document(on=False)['widgets']


def test_end_navigation_is_drawn_and_tapped_below_the_card():
  view = screen(True)
  view.favorites = Mock()
  view._map_layer(None, SimpleNamespace(customization={'layouts': {'large': {}}}))
  drawn = view.onroad.navigation_favorites.render_map_end.call_args.args[:4]
  assert drawn == tuple(nav.end_area().values())
  favorites: ProjectionFavorites = object.__new__(ProjectionFavorites)
  favorites.document = {'destination': {'name': 'x'}, 'favorites': []}
  favorites.card_bounds, favorites.map_rect = None, view._map_end_area
  state = SimpleNamespace(alert=SimpleNamespace(size='none'), customization=layout.projection_customization(view.customization, default_document()))
  x, y, size = map_end_rect(*drawn)
  assert favorites.hit(x + size / 2, y + size / 2, state) == MAP_END
  assert favorites.hit(900, 1000, state) is None
  assert screen(False)._map_end_area()['width'] == 560


@pytest.mark.parametrize('screen_on', (True, False))
@pytest.mark.parametrize('widget_on', (True, False))
def test_streets_download_whenever_a_map_is_drawn(screen_on, widget_on, tmp_path, monkeypatch):
  from openpilot.starpilot.navigation.navtilesd import _map_enabled
  saved = document(on=screen_on)
  saved['widgets']['nav_map']['enabled'] = widget_on
  path = tmp_path / 'layout.json'
  path.write_text(json.dumps(saved))
  monkeypatch.setattr(layout, 'DOCUMENT_PATH', str(path))
  assert _map_enabled() is nav.arrange(saved)['widgets']['nav_map']['enabled'] is (screen_on or widget_on)
  for broken in ('[]', 'null', '{}'):
    path.write_text(broken)
    assert _map_enabled() is False
