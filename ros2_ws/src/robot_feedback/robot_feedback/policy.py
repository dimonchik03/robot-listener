"""Short Ukrainian feedback, with stable event and reason normalization."""
from dataclasses import dataclass
import re
import json
import math

STATE_LABELS = {
    'idle': 'Готовий до завдання', 'accepted': 'Завдання прийнято',
    'planning': 'Планую маршрут', 'locating': 'Визначаю ціль',
    'waiting_user': 'Очікую вашого рішення', 'faulted': 'Рух заблоковано', 'navigating': 'Рухаюся до цілі',
    'recovering': 'Шукаю інший маршрут', 'clarify': 'Потрібне уточнення',
    'clarifying': 'Потрібне уточнення', 'waiting': 'Очікую',
    'waiting_for_clearance': 'Очікую вільного проходу',
    'stopping': 'Зупиняюся', 'stopped': 'Зупинено',
    'arrived': 'Прибув', 'succeeded': 'Завдання виконано',
    'failed': 'Завдання не виконано', 'cancelled': 'Завдання скасовано',
    'canceled': 'Завдання скасовано',
}
REASONS = {
    'no_path': 'Не знаходжу вільного маршруту.',
    'path_blocked': 'Прохід закритий. Чекаю.',
    'obstacle': 'На шляху перешкода. Чекаю.',
    'goal_blocked': 'Не можу під’їхати до цілі.',
    'blocked': 'Прохід закритий. Чекаю.',
    'timeout': 'Час очікування минув.',
    'wait_timeout': 'Час очікування минув.',
    'waiting_timeout': 'Час очікування минув.',
    'nav_timeout': 'Не встигаю дістатися цілі.',
    'unknown_location': 'Не знаю цього місця. Уточніть назву.',
    'object_not_found': 'Не знайшов цей предмет. Назвіть місце, де він стоїть.',
    'object_goal_blocked': 'Бачу предмет, але не можу під’їхати до нього.',
    'object_perception_unavailable': 'Камера зараз недоступна.',
    'position_unavailable': 'Не можу визначити свою позицію на карті.',
    'location_stale': 'Моя карта змінилася. Навчіть це місце ще раз.',
    'location_memory_unavailable': 'Пам’ять місць зараз недоступна.',
    'ambiguous': 'Уточніть, будь ласка, до кого під’їхати.',
    'ambiguous_target': 'Уточніть, будь ласка, ціль.',
    'low_doa_quality': 'Повторіть, будь ласка: до мене.',
    'no_cluster': 'Не визначив вашу позицію. Повторіть звернення.',
    'ray_blocked': 'Між нами перешкода. Змініть позицію.',
    'nav2_unavailable': 'Навігація поки недоступна.',
    'goal_rejected': 'Навігація не прийняла ціль.',
    'nav_failed': 'Не можу завершити рух до цілі.',
    'user_cancel': 'Завдання скасовано.',
    'cancelled': 'Завдання скасовано.',
    'canceled': 'Завдання скасовано.',
    'user_stop': 'Зупинився.',
    'stopped_by_user': 'Зупинився.',
    'fresh_phrase_required': 'Повторіть, будь ласка: до мене.',
    'staged_listen': 'Я ближче. Скажіть, будь ласка: тут.',
    'navigation_failed': 'Не можу завершити рух до цілі.',
    'navigation_timeout': 'Не встигаю дістатися цілі.',
    'arrival_outside_tolerance': 'Не можу підтвердити прибуття до цілі.',
    'nav2_recovery': 'Шукаю інший маршрут.',
    'no_progress_observed': 'Поки не просуваюся до цілі.',
    'wheels_slipping': 'Колеса буксують: попереду перешкода, якої я не бачу.',
    'motion_gate_stopped': 'Зупинився. Очікую вашого рішення.',
    'user_wait_timeout': 'Час очікування минув.',
    'stop_unconfirmed': 'Не підтверджено зупинку. Рух заблоковано.',
}
PHRASES = {
    'accepted': 'Прийняв команду. Визначаю, куди під’їхати.',
    'navigating': 'Їду до цілі.',
    'recovering': 'Шукаю інший маршрут.',
    'clarify': 'Уточніть, будь ласка, команду.',
    'waiting': 'Чекаю. Можна повторити або скасувати завдання.',
    'stopping': 'Зупиняюся.', 'stopped': 'Зупинився.',
    'arrived': 'Я прибув.', 'failed': 'Не можу виконати завдання.',
    'fault': 'Рух заблоковано. Перевірте стан робота.',
}
# A 'navigating' event normally says "Їду до цілі"; search legs are different:
# the first one says what is going on, the following turns stay quiet.
NAVIGATING_REASONS = {
    'search_started': 'Не бачу предмета. Оглядаюся.',
    'search_leg': None,
}
# Status events the monitor raises by itself mid-task. Their point is the
# reason, not the state: while stuck the state is still NAVIGATING, and the
# plain status line would say "Рухаюся до цілі".
STATUS_WARNINGS = frozenset(('no_progress_observed', 'stop_unconfirmed'))
RETRY_QUESTION = 'Спробувати ще раз чи скасувати завдання?'
WAITING_RETRY_REASONS = frozenset(('navigation_failed', 'navigation_timeout',
                                  'arrival_outside_tolerance', 'no_path', 'wheels_slipping'))
CRITICAL_PHRASES = tuple(dict.fromkeys([
    PHRASES[k] for k in ('stopping', 'stopped', 'arrived', 'failed', 'waiting', 'clarify')
] + [t for t in NAVIGATING_REASONS.values() if t] + list(REASONS.values()) + [REASONS[k] + ' ' + RETRY_QUESTION
                            for k in sorted(WAITING_RETRY_REASONS)]))
TERMINAL_STATES = frozenset(('stopped', 'arrived', 'succeeded', 'failed', 'cancelled', 'canceled', 'faulted'))


def norm(value):
    return str(value or '').strip().lower()


def status_text(status):
    state = norm(status.get('state', 'idle'))
    text = STATE_LABELS.get(state, 'Уточнюю стан завдання') + '.'
    target = str(status.get('target_label') or '').strip()[:100]
    if target:
        text += ' Ціль: ' + target + '.'
    reason = norm(status.get('reason'))
    if reason in REASONS and state in ('failed', 'waiting', 'waiting_user', 'clarify', 'clarifying', 'faulted'):
        text += ' ' + REASONS[reason]
    return text


@dataclass(frozen=True)
class Announcement:
    text: str
    priority: int = 1


def announcement(event, status, previous=''):
    kind, reason = norm(event.get('kind')), norm(event.get('reason'))
    if kind == 'where':
        return Announcement(position_text(event), 2)
    if kind == 'status':
        if reason in STATUS_WARNINGS:
            text = REASONS[reason]
            target = str(status.get('target_label') or '').strip()[:100]
            if target:
                text += ' Ціль: ' + target + '.'
            return Announcement(text, 1)
        return Announcement(status_text(status), 2)
    if kind == 'repeat':
        return Announcement(previous or status_text(status), 2)
    if kind not in PHRASES:
        return None
    text = PHRASES[kind]
    if kind == 'navigating' and reason in NAVIGATING_REASONS:
        if NAVIGATING_REASONS[reason] is None:
            return None
        text = NAVIGATING_REASONS[reason]
    if kind in ('failed', 'fault', 'waiting', 'clarify'):
        text = REASONS.get(reason, text)
    if kind == 'waiting' and reason in WAITING_RETRY_REASONS:
        text += ' ' + RETRY_QUESTION
    return Announcement(text, 0 if kind in ('stopping', 'stopped', 'fault') else 1)


def control_message(command, accepted, detail=''):
    """Service diagnostic codes stay in logs; the UI receives Ukrainian prose."""
    if accepted:
        return {'status': 'Стан завдання оновлено.',
                'where': 'Позицію робота запитано.',
                'repeat': 'Повторюю останню відповідь.',
                'retry': 'Повторну спробу запущено.',
                'cancel': 'Скасування завдання надіслано.',
                'stop': 'Зупинку надіслано.'}.get(command, 'Команду передано.')
    return {
        'stale_task': 'Завдання змінилося. Спробуйте ще раз.',
        'request_id_reused': 'Цю команду вже опрацьовано. Спробуйте ще раз.',
        'retry_after_confirmed_stop': 'Спочатку дочекайтеся підтвердженої зупинки.',
        'motion_unavailable': 'Керування рухом поки недоступне.',
        'not_waiting': 'Повторна спроба зараз недоступна.',
        'no_goal': 'Спочатку задайте ціль руху.',
        'no_task': 'Активного завдання немає.',
        'faulted': 'Рух заблоковано. Перевірте стан робота.',
    }.get(norm(detail), 'Ця дія зараз недоступна. Перевірте стан завдання.')


def typed_control(text):
    """Typed control commands bypass the simulated acoustic/TTS listening gate."""
    text = re.sub(r"^робот(?:е)?[\s,:–—-]*", '', norm(text)).strip(' .!?')
    text = re.sub(r'\s+', ' ', text)
    if re.fullmatch(r'(скасуй|скасувати)( завдання)?', text):
        return 'cancel'
    if re.fullmatch(r'(спробуй|спробувати) ще раз', text):
        return 'retry'
    if re.fullmatch(r'повтори( повідомлення)?', text):
        return 'repeat'
    if re.search(r'\bде ти\b', text):
        return 'where'
    if re.search(r'\b(статус|що ти робиш|доповідай)\b', text):
        return 'status'
    return None


def position_text(event):
    """Only a fresh map-frame position supplied by the manager is verbalized."""
    unavailable = 'Не можу визначити свою позицію на карті.'
    if norm(event.get('reason')) != 'position_known':
        return unavailable
    try:
        position = json.loads(event.get('detail') or '{}')
        if not isinstance(position, dict) or position.get('frame') != 'map':
            return unavailable
        values = [position.get('x'), position.get('y')]
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
               for v in values):
            return unavailable
        coordinates = []
        for value in values:
            value = round(value, 1)
            coordinates.append(('мінус ' if value < 0 else '') + format(abs(value), '.1f').replace('.', ','))
        return 'Моя позиція на карті: ікс ' + coordinates[0] + ', ігрек ' + coordinates[1] + ' метра.'
    except (ValueError, TypeError, OverflowError):
        return unavailable
