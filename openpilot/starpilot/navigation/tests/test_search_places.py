import time
import uuid
from unittest.mock import patch

import pytest

from openpilot.starpilot.navigation.owner import NavigationOwner, ValidationError, ConflictError
from openpilot.starpilot.navigation.runtime import RouteRuntime
from openpilot.starpilot.navigation.tests.test_route_runtime import Executor

POI = {'mapbox_id':'poi/id', 'name':'Coffee Shop', 'feature_type':'poi', 'full_address':'123 Main St, Springfield'}
FEATURE = {'features':[{'properties':POI, 'geometry':{'coordinates':[-90.,40.]}}]}
ADDRESS = {'name':'Old address', 'latitude':39., 'longitude':-91.}


@pytest.fixture
def owner(tmp_path):
  result = NavigationOwner(tmp_path/'saved', runtime_source=lambda:None, transient_root=tmp_path/'boot')
  saved = result.configure({'enabled':True, 'token':'pk.synthetic'}, '0', True)
  result.select(ADDRESS, saved['revision'], True)
  return result


def suggest(owner, caller='caller', client=None):
  search_id, client = str(uuid.uuid4()), client or str(uuid.uuid4())
  with patch('openpilot.starpilot.navigation.owner.response_json', return_value={'suggestions':[POI]}) as provider:
    result = owner.search_places('coffee', caller, search_id, client)
  return result[0], provider.call_args.args[2]['session_token'], client


def choose(owner, result, caller='caller', authorized=True):
  with patch('openpilot.starpilot.navigation.owner.response_json', return_value=FEATURE) as provider:
    value = owner.select_place(result['id'], result['searchId'], caller, owner.read()['revision'], authorized)
  return value, provider


def test_selected_place_routes_without_persisting_temporary_coordinates(owner):
  result, session, _ = suggest(owner)
  assert 'latitude' not in result and result['temporary'] is True
  status, provider = choose(owner, result)
  assert provider.call_args.args[2]['session_token'] == session
  assert status['destination']['name'] == 'Coffee Shop'
  assert status['destination']['address'] == '123 Main St, Springfield'
  assert status['destination']['temporary'] is True
  assert owner.read()['destination'] is None
  assert [row['name'] for row in status['recents']] == ['Old address']
  assert 'Coffee Shop' not in owner.path.read_text()
  second = NavigationOwner(owner.root, runtime_source=lambda:None, transient_root=owner.transient_root)
  executor = Executor()
  runtime = RouteRuntime(second, engine=type('Engine',(),{'fetch':None})(), executor=executor)
  assert runtime.update(10, (9,(-90.01,40.),0.,0.),1)['destinationName'] == 'Coffee Shop'
  assert len(executor.jobs) == 1
  with pytest.raises(ValidationError):
    choose(owner, result)
  unmarked = {key:value for key,value in status['destination'].items() if key != 'temporary'}
  with pytest.raises(ValidationError, match='cannot be saved'):
    owner.select(unmarked, status['revision'], True)
  with patch('openpilot.starpilot.navigation.owner.time.monotonic', return_value=time.monotonic() + 50000):
    assert owner.read_routing()['destination'] is None
  assert not list(owner.transient_root.glob('*.json'))


def test_recents_move_to_top_dedupe_and_are_editable(owner):
  owner.select({'name': 'Coffee Shop', 'latitude': 40., 'longitude': -90.}, owner.read()['revision'], True)
  cleared = owner.clear(owner.read()['revision'], True)
  assert cleared['destination'] is None and len(cleared['recents']) == 2
  again = owner.select(ADDRESS, cleared['revision'], True)
  assert [row['name'] for row in again['recents']] == ['Old address', 'Coffee Shop']
  removed = owner.remove_recent(again['recents'][1]['id'], again['revision'], True)
  assert [row['name'] for row in removed['recents']] == ['Old address']
  assert owner.clear_recents(removed['revision'], True)['recents'] == []
  revision = owner.read()['revision']
  for index in range(12):
    revision = owner.select({'name': f'Place {index}', 'latitude': 30. + index, 'longitude': -90.}, revision, True)['revision']
  recents = owner.read()['recents']
  assert len(recents) == 12 and recents[0]['name'] == 'Place 11' and recents[-1]['name'] == 'Place 0'


def test_favorite_edits_keep_route_and_labels_are_unique(owner):
  status = owner.select({'name': 'Coffee Shop', 'latitude': 40., 'longitude': -90.}, owner.read()['revision'], True)
  saved = owner.favorite(ADDRESS,status['revision'],True)
  saved = owner.favorite(status['destination'],saved['revision'],True)
  assert saved['destination']['name'] == 'Coffee Shop'
  assert [row['name'] for row in saved['favorites']] == ['Old address', 'Coffee Shop']
  coffee, old = saved['favorites'][1]['id'], saved['favorites'][0]['id']
  home = owner.label_favorite(coffee, 'home', saved['revision'], True)
  assert [(row['name'], row.get('label')) for row in home['favorites']] == [('Coffee Shop', 'home'), ('Old address', None)]
  moved = owner.label_favorite(old, 'home', home['revision'], True)
  assert [(row['name'], row.get('label')) for row in moved['favorites']] == [('Old address', 'home'), ('Coffee Shop', None)]
  work = owner.label_favorite(coffee, 'work', moved['revision'], True)
  assert [row.get('label') for row in work['favorites']] == ['home', 'work']
  unlabeled = owner.label_favorite(coffee, None, work['revision'], True)
  assert 'label' not in unlabeled['favorites'][1]
  with pytest.raises(ValidationError):
    owner.label_favorite(coffee, 'gym', unlabeled['revision'], True)
  with pytest.raises(ValidationError):
    owner.label_favorite('missing', 'home', unlabeled['revision'], True)
  removed = owner.remove_favorite(old,unlabeled['revision'],True)
  assert removed['destination']['name'] == 'Coffee Shop' and [row['name'] for row in removed['favorites']] == ['Coffee Shop']


PERMANENT = {'features':[{'properties':{'name':'125 Main St', 'full_address':'125 Main St, Springfield'},
                          'geometry':{'coordinates':[-90.0001, 40.0001]}}]}


def test_suggestion_star_saves_the_permanent_address_and_keeps_routing(owner):
  result, _, _ = suggest(owner)
  before = owner.read()
  with patch('openpilot.starpilot.navigation.owner.response_json', side_effect=[FEATURE, PERMANENT]) as provider:
    saved = owner.favorite_place(result['id'], result['searchId'], 'caller', before['revision'], True, label='home')
  reverse = provider.call_args_list[1].args
  assert reverse[1].endswith('/geocode/v6/reverse') and reverse[2]['permanent'] == 'true'
  assert (reverse[2]['longitude'], reverse[2]['latitude']) == ('-90.000000', '40.000000')
  assert [(row['name'], row.get('label')) for row in saved['favorites']] == [('125 Main St', 'home')]
  assert 'Coffee Shop' not in owner.path.read_text()


@pytest.mark.parametrize('lookup', [PERMANENT, FEATURE])  # FEATURE: the address point equals the route point
def test_temporary_destination_star_saves_permanent_address(owner, lookup):
  status, _ = choose(owner, suggest(owner)[0])
  with patch('openpilot.starpilot.navigation.owner.response_json', return_value=lookup):
    saved = owner.favorite(status['destination'], status['revision'], True, label='work')
  assert saved['destination']['temporary'] is True and saved['destination']['name'] == 'Coffee Shop'
  assert len(saved['favorites']) == 1 and saved['favorites'][0]['label'] == 'work'
  assert 'temporary' not in saved['favorites'][0]
  assert owner.read_routing()['destination']['temporary'] is True


def test_temporary_place_without_an_address_is_not_saved(owner):
  status, _ = choose(owner, suggest(owner)[0])
  with patch('openpilot.starpilot.navigation.owner.response_json', return_value={'features':[]}):
    with pytest.raises(ValidationError, match='No street address'):
      owner.favorite(status['destination'], status['revision'], True)
  assert owner.read()['favorites'] == []


def test_address_search_requests_only_temporary_results(owner):
  with patch('openpilot.starpilot.navigation.owner.response_json', return_value={'features': []}) as provider:
    assert owner.search('100 Main Street') == []
  request = provider.call_args.args[2]
  assert request['permanent'] == 'false'
  assert request['autocomplete'] == 'false'
  assert owner.geocode_budget.used == 1


def test_address_search_stops_before_temporary_free_allowance(owner):
  assert owner.geocode_budget.limit == 99_000
  owner.geocode_budget.used = owner.geocode_budget.limit
  with patch('openpilot.starpilot.navigation.owner.response_json') as provider:
    with pytest.raises(ValidationError, match='free Mapbox address lookups'):
      owner.search('100 Main Street')
  provider.assert_not_called()


def test_place_fallback_never_requests_permanent_geocoding(owner):
  with patch('openpilot.starpilot.navigation.owner.response_json', side_effect=[{'suggestions': []}, {'features': []}]) as provider:
    assert owner.search_places('100 Main Street', 'caller', str(uuid.uuid4()), str(uuid.uuid4())) == []
  assert len(provider.call_args_list) == 2
  assert provider.call_args_list[-1].args[2]['permanent'] == 'false'


def test_home_work_remain_on_device_after_restart_without_search(owner):
  revision = owner.read()['revision']
  for label, place in (('home', ADDRESS), ('work', {'name': 'Work', 'latitude': 40., 'longitude': -90.})):
    revision = owner.favorite(place, revision, True, label=label)['revision']
  with patch('openpilot.starpilot.navigation.owner.response_json', side_effect=AssertionError('saved destinations must not search')):
    restored = NavigationOwner(owner.root, runtime_source=lambda: None, transient_root=owner.transient_root)
    favorites = restored.read()['favorites']
    assert {place['label'] for place in favorites} == {'home', 'work'}
    selected = restored.select(favorites[0], restored.read()['revision'], True)
    assert selected['destination']['name'] == favorites[0]['name']


def test_temporary_destination_supports_full_unicode_address(owner):
  result, _, _ = suggest(owner)
  feature = {'features': [{'properties': {**POI, 'name': '🏠' * 256, 'full_address': '🏠' * 512},
                           'geometry': {'coordinates': [-90., 40.]}}]}
  with patch('openpilot.starpilot.navigation.owner.response_json', return_value=feature):
    status = owner.select_place(result['id'], result['searchId'], 'caller', owner.read()['revision'], True)
  assert status['destination']['address'] == '🏠' * 512
  assert owner.read()['destination'] is None


def test_save_home_and_work_in_one_change_without_changing_destination(owner):
  saved = owner.favorite(ADDRESS, owner.read()['revision'], True, label='home')
  before = owner.read()
  coffee = {'name': 'Coffee Shop', 'latitude': 40., 'longitude': -90.}
  saved = owner.favorite(coffee, before['revision'], True, label='home')
  assert [(row['name'], row.get('label')) for row in saved['favorites']] == [('Coffee Shop', 'home'), ('Old address', None)]
  assert saved['destination']['name'] == 'Old address'
  before = owner.read()
  with pytest.raises(ValidationError):
    owner.favorite(ADDRESS, before['revision'], True, label='invalid')
  assert owner.read() == before


def test_legacy_settings_without_recents_still_load(owner):
  import json
  value = json.loads(owner.path.read_text())
  del value['recents']
  owner.path.write_text(json.dumps(value))
  assert owner.read()['recents'] == []
  assert owner.snapshot()['destination']['name'] == 'Old address'


def test_rejected_authority_and_interrupted_commit_keep_previous_route(owner):
  result, _, _ = suggest(owner)
  choose(owner,result)
  prior = owner.snapshot()
  result, _, _ = suggest(owner)
  checks = iter((True,True,False))
  with pytest.raises(PermissionError):
    choose(owner,result,authorized=lambda:next(checks))
  assert owner.snapshot()['destination'] == prior['destination']
  assert owner.snapshot()['revision'] == prior['revision']
  result, _, _ = suggest(owner)
  with patch('openpilot.starpilot.navigation.owner.os.replace', side_effect=lambda source,dest,**kw:
             (_ for _ in ()).throw(OSError('synthetic crash')) if dest == owner.path else
             __import__('os').rename(source,dest,**kw)):
    with pytest.raises(OSError):
      choose(owner,result)
  assert owner.snapshot()['destination'] == prior['destination']


def test_sessions_are_caller_and_tab_scoped_cancelled_expired_and_single_use(owner):
  first, session1, client = suggest(owner)
  other, session2, _ = suggest(owner)
  assert session1 != session2
  newest, _, _ = suggest(owner, client=client)
  with pytest.raises(ValidationError):
    choose(owner,first)
  with pytest.raises(ValidationError):
    choose(owner,newest,caller='other-caller')
  owner.cancel_search('caller', newest['searchId'])
  with pytest.raises(ValidationError):
    choose(owner,newest)
  with patch('openpilot.starpilot.navigation.owner.time.monotonic',return_value=time.monotonic()+181):
    with pytest.raises(ValidationError):
      choose(owner,other)
  for _ in range(8):
    suggest(owner,caller='bounded')
  with pytest.raises(ValidationError,match='Too many'):
    suggest(owner,caller='bounded')


def test_invalid_retrieve_and_stale_revision_do_not_change_saved_destination(owner):
  result, _, _ = suggest(owner)
  before = owner.path.read_bytes()
  with patch('openpilot.starpilot.navigation.owner.response_json',return_value={'features':[]}):
    with pytest.raises(ValidationError):
      owner.select_place(result['id'],result['searchId'],'caller',owner.read()['revision'],True)
  assert owner.path.read_bytes() == before
  result, _, _ = suggest(owner)
  owner.favorite(ADDRESS,owner.read()['revision'],True)
  with pytest.raises(ValidationError):
    choose(owner,result)


def test_address_fallback_and_symlink_safe_ephemeral_state(owner,tmp_path):
  with patch('openpilot.starpilot.navigation.owner.response_json',return_value={'suggestions':[]}), \
       patch.object(owner,'search',return_value=[ADDRESS]) as fallback:
    assert owner.search_places('100 Main','caller',str(uuid.uuid4()),str(uuid.uuid4())) == [ADDRESS]
  fallback.assert_called_once_with('100 Main')
  owner.transient_root.rmdir()
  owner.transient_root.symlink_to(tmp_path)
  with pytest.raises(OSError):
    owner.record_routes(owner.read()['revision'], [])


def test_cancel_during_provider_does_not_start_address_fallback(owner):
  search_id, client_id = str(uuid.uuid4()), str(uuid.uuid4())
  def cancelled(*args):
    owner.cancel_search('caller',search_id)
    return {'suggestions':[]}
  with patch('openpilot.starpilot.navigation.owner.response_json',side_effect=cancelled), \
       patch.object(owner,'search') as fallback:
    with pytest.raises(ValidationError):
      owner.search_places('coffee','caller',search_id,client_id)
    fallback.assert_not_called()


def test_slow_retrieve_allows_keychange_and_rejects_stale_result(owner):
  import threading
  result, _, _ = suggest(owner)
  entered, release = threading.Event(), threading.Event()
  errors = []
  def slow(*args):
    entered.set()
    assert release.wait(2)
    return FEATURE
  def worker():
    try:
      owner.select_place(result['id'],result['searchId'],'caller',owner.read()['revision'],True)
    except Exception as error:
      errors.append(error)
  with patch('openpilot.starpilot.navigation.owner.response_json',side_effect=slow):
    thread = threading.Thread(target=worker)
    thread.start()
    assert entered.wait(2)
    try:
      changed = owner.configure({'token':'pk.changed'},owner.read()['revision'],True)
      assert changed['destination']['name'] == 'Old address'
    finally:
      release.set()
      thread.join(2)
  assert not thread.is_alive() and len(errors) == 1 and isinstance(errors[0], ConflictError)
  assert owner.snapshot()['destination']['name'] == 'Old address'


def test_recents_keep_at_least_five_most_recent_first_and_cap(owner):
  from openpilot.starpilot.navigation.owner import MAX_RECENTS
  assert MAX_RECENTS >= 5
  revision = owner.read()['revision']
  for index in range(MAX_RECENTS + 5):
    revision = owner.select({'name': f'Place {index}', 'latitude': 30. + index, 'longitude': -90.}, revision, True)['revision']
  names = [row['name'] for row in owner.read()['recents']]
  assert len(names) == MAX_RECENTS
  assert names[:5] == [f'Place {MAX_RECENTS + 4 - n}' for n in range(5)]  # newest first
  assert names[-1] == f'Place {5}'  # oldest ones fell off the end


def test_renavigating_moves_a_place_to_the_top_without_duplicating(owner):
  revision = owner.read()['revision']
  places = [{'name': f'Place {index}', 'latitude': 30. + index, 'longitude': -90.} for index in range(6)]
  for place in places:
    revision = owner.select(place, revision, True)['revision']
  revision = owner.select(places[2], revision, True)['revision']
  names = [row['name'] for row in owner.read()['recents']]
  assert names[:3] == ['Place 2', 'Place 5', 'Place 4']
  assert len(names) == len(set(names))


def test_old_single_entry_recents_still_load(owner):
  import json
  value = json.loads(owner.path.read_text())
  assert [row['name'] for row in value['recents']] == ['Old address']
  value['recents'] = [value['recents'][0]]  # the old format: one stored place
  owner.path.write_text(json.dumps(value))
  assert [row['name'] for row in owner.read()['recents']] == ['Old address']
  revision = owner.read()['revision']
  after = owner.select({'name': 'Next', 'latitude': 31., 'longitude': -90.}, revision, True)
  assert [row['name'] for row in after['recents']] == ['Next', 'Old address']


def test_end_when_offroad_setting_defaults_on_and_round_trips(owner):
  from openpilot.starpilot.navigation.owner import END_WHEN_OFFROAD
  import json
  value = json.loads(owner.path.read_text())
  value.pop(END_WHEN_OFFROAD, None)  # a document written before the setting existed
  owner.path.write_text(json.dumps(value))
  assert owner.read()[END_WHEN_OFFROAD] is True and owner.snapshot()[END_WHEN_OFFROAD] is True  # on by default (Peter 2026-11-15)
  off = owner.configure({END_WHEN_OFFROAD: False}, owner.read()['revision'], True)
  assert off[END_WHEN_OFFROAD] is False and off['destination']['name'] == 'Old address'  # does not drop the route
  on = owner.configure({END_WHEN_OFFROAD: True}, off['revision'], True)
  assert on[END_WHEN_OFFROAD] is True and on['destination']['name'] == 'Old address'
  with pytest.raises(ValidationError):
    owner.configure({END_WHEN_OFFROAD: 'yes'}, on['revision'], True)
