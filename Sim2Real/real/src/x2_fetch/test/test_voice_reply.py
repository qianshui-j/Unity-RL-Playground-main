import pytest
from x2_fetch.workflow import interaction_reply


@pytest.mark.parametrize('text,name', [('去厨房给我拿一瓶水', '厨房'), ('到客厅给我取水', '客厅'),
                                     ('去厨房门口拿水', '厨房门口')])
def test_reply_uses_spoken_location_without_map(text, name):
    assert interaction_reply(text, ['厨房', '客厅', '厨房门口']) == f'好嘞，我这就去{name}帮你拿'


@pytest.mark.parametrize('text', ['不要去厨房拿水', '厨房在哪里', '去厨房看看', '好嘞，我这就去厨房帮你拿'])
def test_negative_unrelated_or_own_confirmation_is_not_a_new_request(text):
    assert interaction_reply(text, ['厨房', '客厅']) is None


@pytest.mark.parametrize('text', ['去厨房和客厅拿水', '去阳台拿水'])
def test_ambiguous_or_unconfigured_test_location_not_guessed(text):
    with pytest.raises(ValueError, match='唯一地点'):
        interaction_reply(text, ['厨房', '客厅'])
