-- Street Robot — Supabase (PostgreSQL) schema
-- Supabase Dashboard -> SQL Editor ga joylab Run bosing.

CREATE TABLE IF NOT EXISTS public.litter_reports (
  id text PRIMARY KEY,
  robot_id text NOT NULL,
  created_at double precision NOT NULL,
  lat double precision NOT NULL,
  lon double precision NOT NULL,
  accuracy_m double precision,
  heading_deg double precision,
  label text,
  confidence double precision,
  source text,
  maps_url text,
  cleaned boolean DEFAULT false
);

CREATE INDEX IF NOT EXISTS idx_litter_reports_created_at
  ON public.litter_reports (created_at DESC);

-- Xavfsizlik: ixtiyoriy RLS (service_role key serverdan yozganda RLS ni chetlab o'tadi;
-- agar anon key ishlatsangiz, faqat o'zingizga kerakli policy larni yoqing).
ALTER TABLE public.litter_reports ENABLE ROW LEVEL SECURITY;
