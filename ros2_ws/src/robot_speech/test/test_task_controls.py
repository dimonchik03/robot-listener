import pytest
from robot_speech.grammar import parse


@pytest.mark.parametrize('text,expected', [
    ('Стоп, спробуй ще раз', 'stop'), ('Роботе, скасуй завдання', 'cancel'),
    ('спробуй ще раз', 'retry'), ('повтори повідомлення', 'repeat'),
    ('статус', 'status'), ('де ти', 'where'), ('до мене', 'come_here'),
])
def test_controls(text, expected):
    assert parse(text)['intent'] == expected


def test_refinement_requires_active_task():
    assert parse('тут') is None
    assert parse('тут', episode_active=True)['is_refinement']
