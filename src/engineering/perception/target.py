"""Demo text adapter. Perception consumes categories, not the extraction method."""
import re


def category_request(category, classes, *, text='', source='category'):
    """Common category interface for the current rules or a future language model."""
    category = category.strip()
    if not category:
        return None
    for index, item in enumerate(classes):
        if item['name'] == category:
            return {'class_id': index, 'category': category, 'label': item['label'],
                    'text': text, 'source': source}
    raise ValueError(f'当前静态模型不包含类别：{category}')


def extract_demo_category(text, classes, aliases):
    """Category-only demo: one positive target, preserving the original instruction."""
    text = text.strip()
    if not text:
        return None
    if any(word in text for word in ('不要', '不是', '别找', '不找', '而不是')):
        raise ValueError('当前规则入口仅支持一个正向类别目标，不解析否定或关系')
    candidates = []
    for item in classes:
        words = [item['name'], item['label'], *aliases.get(item['name'], [])]
        for word in words:
            if word.isascii():
                found = re.search(r'(?<!\w)' + re.escape(word) + r'(?!\w)', text, flags=re.IGNORECASE)
            else:
                found = word in text
            if found:
                candidates.append(item['name'])
                break
    if len(candidates) != 1:
        raise ValueError('请指定一个目标类别：' + '、'.join(item['label'] for item in classes))
    return category_request(candidates[0], classes, text=text, source='demo_rules')
