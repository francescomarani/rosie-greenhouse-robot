function formatReadingTimestamp(timestamp, includeSeconds = true) {
  const date = new Date(timestamp);

  if (Number.isNaN(date.getTime())) {
    return "--";
  }

  return date.toLocaleTimeString([], {
    hour: "2-digit",
    minute: "2-digit",
    ...(includeSeconds ? { second: "2-digit" } : {}),
    hour12: includeSeconds ? undefined : false,
  });
}

export function getPlanterTimeline(readings) {
  return Array.from(new Set(readings.map((reading) => reading.timestamp)))
    .sort((left, right) => Date.parse(left) - Date.parse(right))
    .map((timestamp) => ({
      timestamp,
      label: formatReadingTimestamp(timestamp, false),
    }));
}

export function getPlanterById(id, selectedTimestamp, readings) {
  if (id === null || id === undefined) {
    return undefined;
  }

  const planterId = Number(id);

  if (!Number.isInteger(planterId)) {
    return undefined;
  }

  const selectedTime = Date.parse(selectedTimestamp);
  const planterReadings = readings.filter(
    (reading) => reading.planterId === planterId
  );
  const reading = planterReadings.reduce((latest, candidate) => {
    const candidateTime = Date.parse(candidate.timestamp);

    if (
      Number.isNaN(selectedTime) ||
      candidateTime > selectedTime ||
      (latest && candidateTime <= Date.parse(latest.timestamp))
    ) {
      return latest;
    }

    return candidate;
  }, null);

  return {
    id: planterId,
    label: `Planter ${planterId}`,
    ...(reading || {}),
    lastUpdated: reading
      ? formatReadingTimestamp(reading.lastUpdatedAt || reading.timestamp)
      : null,
  };
}
